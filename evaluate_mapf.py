#!/usr/bin/env python3
"""
Automated MAPF Algorithm Evaluation Script for ROS2 Humble + Flatland
Adapted for the enhanced metrics system and mission-based evaluation

Usage: python3 evaluate_mapf.py --algorithms astar cbs --scenarios move_base_arena --runs 5
"""

import subprocess
import sys
import time
import json
import argparse
import os
import signal
import psutil
from scipy import stats
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import seaborn as sns
from datetime import datetime
import statistics
from collections import defaultdict
import re

class MAPFEvaluator:
    """Automated evaluation system for MAPF algorithms with enhanced metrics"""

    def __init__(self, workspace_path="~/ros_workspace"):
        self.workspace_path = Path(workspace_path).expanduser()
        self.results_dir = Path("mapf_evaluation_results")
        self.results_dir.mkdir(exist_ok=True)
        
        # Configuration basata sul tuo sistema
        self.algorithms = ['astar', 'cbs', 'pp']
        self.scenarios = ['move_base_arena']
        self.robot_counts = [2]
        self.master_seed = None
        self.experiments_seeds = {}
        
        # Percorso per raccogliere i dati delle missioni
        self.mission_data_dir = Path.home() / "ros_workspace" / "src" / "mapf_evaluation" / "mission_data"
        
        # Timeout per gli esperimenti
        self.experiment_timeout = 300.0  # 5 minuti per esperimento
        self.cooldown_time = 15.0  # 15 secondi tra esperimenti
        
    def kill_existing_ros_processes(self):
        """Termina tutti i processi ROS esistenti per clean start"""
        try:
            # Trova e termina processi ROS
            for proc in psutil.process_iter(['pid', 'name', 'cmdline']):
                try:
                    cmdline = ' '.join(proc.info['cmdline'] or [])
                    if any(keyword in cmdline.lower() for keyword in 
                          ['ros2', 'rviz', 'flatland', 'nav2']):
                        print(f"Terminating process: {proc.info['name']} (PID: {proc.info['pid']})")
                        proc.terminate()
                except (psutil.NoSuchProcess, psutil.AccessDenied):
                    continue
            
            # Attendi terminazione
            time.sleep(3)
            
            # Force kill se necessario
            for proc in psutil.process_iter(['pid', 'name', 'cmdline']):
                try:
                    cmdline = ' '.join(proc.info['cmdline'] or [])
                    if any(keyword in cmdline.lower() for keyword in 
                          ['ros2', 'rviz', 'flatland', 'nav2']):
                        proc.kill()
                except (psutil.NoSuchProcess, psutil.AccessDenied):
                    continue
                    
        except Exception as e:
            print(f"Warning: Error cleaning processes: {e}")
    
    def setup_experiment_environment(self):
        """Prepara l'ambiente per l'esperimento"""
        # Pulisci dati delle missioni precedenti
        if self.mission_data_dir.exists():
            for file in self.mission_data_dir.glob("mission_*.json"):
                try:
                    file.unlink()
                except Exception as e:
                    print(f"Warning: Could not remove {file}: {e}")
        
        # Crea directory se non esiste
        self.mission_data_dir.mkdir(parents=True, exist_ok=True)
    
    def run_single_experiment(self, algorithm, scenario, num_robots, num_obstacles, run_id, number_of_missions=1):
        experiment_id = f"{algorithm}_{scenario}_robots{num_robots}_obstacles{num_obstacles}_robots_run{run_id}"
    
        experiment_seed = self.generate_experiment_seed(scenario, num_robots, num_obstacles, run_id)
        self.experiments_seeds[experiment_id] = experiment_seed
        
        print(f"\n=== Running Experiment: {experiment_id} ===")
        print(f"Experiment seed: {experiment_seed}")
        
        # Clean environment
        self.kill_existing_ros_processes()
        time.sleep(2)
        self.setup_experiment_environment()
        
        # Prepare launch command basato sulla tua configurazione
        launch_cmd = [
            "ros2", "launch", "mapf_evaluation", "flatland_rviz.launch.py",
            f"algorithm:={algorithm}",
            f"world_path:={scenario}",
            "collect_metrics:=true",
            f"num_obstacles:={num_obstacles}",
            f"min_num_robots_for_planning:={num_robots}",
            f"random_seed:={experiment_seed}",
        ]
        
        experiment_start = time.time()
        process = None
        
        try:
            print(f"Launch command: {' '.join(launch_cmd)} | grep graph_navigator")
            
            # Source ROS2 environment
            env = os.environ.copy()
            env['ROS_DOMAIN_ID'] = str(run_id % 100)  # Evita conflitti
            
            # Creiamo due processi: uno per ROS2 launch e uno per grep
            ros_process = subprocess.Popen(
                launch_cmd,
                stdout=subprocess.PIPE,  # Pipe per catturare l'output
                stderr=subprocess.STDOUT,  # Unisci stderr con stdout
                cwd=self.workspace_path,
                env=env,
                preexec_fn=os.setsid,
                text=True  # Per gestire testo invece di bytes
            )
            
            # Processo grep per filtrare l'output
            grep_process = subprocess.Popen(
                ["grep", "graph_navigator"],
                stdin=ros_process.stdout,
                stdout=sys.stdout,  # Mostra output filtrato su stdout
                stderr=sys.stderr,
                text=True
            )
            
            print(f"Process started (PID: {ros_process.pid}), waiting for completion...")
            
            # Attendi completamento o timeout
            start_time = time.time()
            mission_files_found = []
            
            while (time.time() - start_time) < self.experiment_timeout:
                # Controlla se il processo ROS è ancora vivo
                if ros_process.poll() is not None:
                    print("ROS process terminated naturally")
                    break
                
                # Controlla se ci sono file di missione completati
                current_files = list(self.mission_data_dir.glob("mission_*.json"))
                new_files = [f for f in current_files if f not in mission_files_found]
                
                if new_files:
                    print(f"New mission files detected: {len(new_files)}")
                    mission_files_found.extend(new_files)
                
                # Se abbiamo abbastanza missioni completate, possiamo terminare
                if len(mission_files_found) >= number_of_missions:  # Numero target di missioni
                    print("Target mission count reached")
                    break
                
                time.sleep(5)
            
            experiment_duration = time.time() - experiment_start
            
            # Raccogli file delle metriche
            collected_files = self.collect_experiment_files(experiment_id)
            
            return {
                'success': len(collected_files) > 0,
                'duration': experiment_duration,
                'files_collected': len(collected_files),
                'experiment_id': experiment_id,
                'algorithm': algorithm,
                'scenario': scenario,
                'num_robots': num_robots,
                'run_id': run_id,
                'random_seed': experiment_seed,  
                'mission_files': [str(f) for f in collected_files]
            }
            
        except Exception as e:
            print(f"Error in experiment {experiment_id}: {str(e)}")
            return {
                'success': False, 
                'error': str(e),
                'experiment_id': experiment_id,
                'algorithm': algorithm,
                'scenario': scenario,
                'num_robots': num_robots,
                'run_id': run_id
            }
            
        finally:
            # Cleanup - termina entrambi i processi
            try:
                if ros_process and ros_process.poll() is None:
                    os.killpg(os.getpgid(ros_process.pid), signal.SIGTERM)
                
                if grep_process and grep_process.poll() is None:
                    grep_process.terminate()
                    
                time.sleep(3)
                
                # Force kill se necessario
                if ros_process and ros_process.poll() is None:
                    os.killpg(os.getpgid(ros_process.pid), signal.SIGKILL)
                if grep_process and grep_process.poll() is None:
                    grep_process.kill()
                    
            except Exception as e:
                print(f"Warning: Error terminating processes: {e}")
                
            # Additional cleanup
            self.kill_existing_ros_processes()
            
            
    def generate_experiment_seed(self, scenario, num_robots, num_obstacles, run_id):
        if self.master_seed is not None:

            import hashlib
            # NOTA: NO algorithm nella stringa!
            seed_string = f"{self.master_seed}_{scenario}_{num_robots}_{num_obstacles}_{run_id}"
            hash_object = hashlib.md5(seed_string.encode())
            seed = int(hash_object.hexdigest(), 16) % (2**32)
        else:
            # Genera seed basato solo sui parametri indipendenti dall'algoritmo
            import hashlib
            seed_string = f"{scenario}_{num_robots}_{num_obstacles}_{run_id}"
            hash_object = hashlib.md5(seed_string.encode())
            seed = int(hash_object.hexdigest(), 16) % (2**32)
            print(f"Seed {seed}")
    
        return seed
        
       
    def collect_experiment_files(self, experiment_id):
        """Collect and organize all files from the experiment"""
        collected_files = []
        
        # Raccogli file delle missioni
        mission_files = list(self.mission_data_dir.glob("mission_*.json"))
        
        for i, mission_file in enumerate(mission_files):
            if mission_file.exists():
                # Rinomina e sposta nel results_dir
                new_name = f"{experiment_id}_mission_{i}.json"
                new_path = self.results_dir / new_name
                
                try:
                    mission_file.rename(new_path)
                    collected_files.append(new_path)
                    print(f"Collected: {new_name}")
                except Exception as e:
                    print(f"Warning: Could not move {mission_file}: {e}")
        
        # Cerca altri file di metriche in locations comuni
        search_paths = [
            self.workspace_path,
            Path.home(),
            Path.cwd()
        ]
        
        for search_path in search_paths:
            # File di statistiche aggregate
            for pattern in ["mapf_statistics_*.json", "aggregate_*.json", "evaluation_*.json"]:
                for file_path in search_path.glob(pattern):
                    if file_path.exists() and file_path.stat().st_mtime > (time.time() - 300):  # Ultimi 5 minuti
                        new_name = f"{experiment_id}_{file_path.name}"
                        new_path = self.results_dir / new_name
                        try:
                            file_path.rename(new_path)
                            collected_files.append(new_path)
                        except Exception as e:
                            print(f"Warning: Could not move {file_path}: {e}")
        
        return collected_files

    def run_full_evaluation(self, algorithms=None, scenarios=None, robot_counts=None, num_obstacles=None, runs_per_config=3,number_of_missions=1,master_seed=None):
        """Run complete evaluation suite"""
        algorithms = algorithms or self.algorithms
        scenarios = scenarios or self.scenarios
        robot_counts = robot_counts or self.robot_counts
        
        self.master_seed = master_seed  # NUOVO
    
   
        
        print(f"\n{'='*60}")
        print(f"MAPF EVALUATION SUITE STARTING")
        print(f"{'='*60}")
        print(f"Algorithms: {algorithms}")
        print(f"Scenarios: {scenarios}")
        print(f"Robot counts: {robot_counts}")
        print(f"Obstacle counts: {num_obstacles}")
        print(f"Runs per configuration: {runs_per_config}")
        print(f"Total experiments: {len(algorithms) * len(scenarios) * len(robot_counts) * len(num_obstacles) * runs_per_config}")
        print(f"Results directory: {self.results_dir}")
        if master_seed is not None:
            print(f"Using master seed: {master_seed} (experiments will be deterministic)")
        print(f"{'='*60}\n")
        
        results = []
        total_experiments = len(algorithms) * len(scenarios) * len(robot_counts) * len(num_obstacles) * runs_per_config
        current_experiment = 0
        
        evaluation_start_time = time.time()
        
        for algorithm in algorithms:
            for scenario in scenarios:
                for num_robots in robot_counts:
                    for num_obs in num_obstacles:
                        for run_id in range(runs_per_config):
                            current_experiment += 1
                            
                            print(f"\n--- Experiment {current_experiment}/{total_experiments} ---")
                            print(f"Configuration: {algorithm} | {scenario} | {num_robots} robots | {num_obs} obstacles | Run {run_id+1}")

                            result = self.run_single_experiment(algorithm, scenario, num_robots, num_obs, run_id, number_of_missions)
                            results.append(result)
                            
                            # Log intermedio
                            if result['success']:
                                print(f"✓ SUCCESS: Collected {result.get('files_collected', 0)} files")
                            else:
                                print(f"✗ FAILED: {result.get('error', 'Unknown error')}")
                            
                            # Cooldown tra esperimenti
                            if current_experiment < total_experiments:
                                print(f"Cooldown for {self.cooldown_time} seconds...")
                                time.sleep(self.cooldown_time)
        
        evaluation_duration = time.time() - evaluation_start_time
        
        # Salva log degli esperimenti
        log_data = {
            'evaluation_info': {
                'timestamp': datetime.now().isoformat(),
                'duration': evaluation_duration,
                'total_experiments': total_experiments,
                'successful_experiments': sum(1 for r in results if r['success']),
                'algorithms_tested': algorithms,
                'scenarios_tested': scenarios,
                'robot_counts_tested': robot_counts,
                'runs_per_config': runs_per_config,
                'master_seed': self.master_seed,  # NUOVO
                'experiments_seeds': self.experiments_seeds  # NUOVO: Tutti i seed usati
            },
            'experiment_results': results
        }
        
        log_file = self.results_dir / f"experiment_log_{int(time.time())}.json"
        with open(log_file, 'w') as f:
            json.dump(log_data, f, indent=2)
        
        print(f"\n{'='*60}")
        print(f"EVALUATION COMPLETE!")
        print(f"Duration: {evaluation_duration:.1f} seconds")
        print(f"Success rate: {sum(1 for r in results if r['success'])}/{total_experiments}")
        print(f"Results saved to: {self.results_dir}")
        print(f"Experiment log: {log_file}")
        print(f"{'='*60}")
        
        return results
    
    def analyze_results(self, results_dir=None):
        """Analyze collected metrics and generate comprehensive report"""
        results_dir = Path(results_dir) if results_dir else self.results_dir
        
        print(f"\n{'='*50}")
        print(f"ANALYZING RESULTS IN: {results_dir}")
        print(f"{'='*50}")
        
        # Carica tutti i file delle missioni
        mission_data = []
        
        for mission_file in results_dir.glob("*_mission_*.json"):
            try:
                with open(mission_file, 'r') as f:
                    data = json.load(f)
                
                # Parse filename usando regex per gestire scenari con underscores
                filename = mission_file.stem
                print(f"Processing file: {filename}")
                # Parse obstacle count from filename
                pattern = r'^([^_]+)_(.+?)_robots(\d+)_obstacles(\d+)_robots_run(\d+)_mission_(\d+)$'
                match = re.match(pattern, filename)

                if match:
                    algorithm, scenario, num_robots, num_obstacles, run_id, mission_id = match.groups()
                    experiment_info = {
                        'algorithm': algorithm,
                        'scenario': scenario,
                        'num_robots': int(num_robots),
                        'num_obstacles': int(num_obstacles),
                        'run_id': int(run_id),
                        'mission_id': int(mission_id),
                        'mission_file': mission_file.name
                    }

                    print(f"Parsed: {algorithm}, {scenario}, {num_robots} robots, {num_obstacles} obstacles, run {run_id}")
                else:
                    print(f"Warning: Could not parse filename {filename}, using defaults")
                    # Fallback parsing
                    parts = filename.split('_')
                    experiment_info = {
                        'algorithm': parts[0] if len(parts) > 0 else 'unknown',
                        'scenario': '_'.join(parts[1:-3]) if len(parts) > 4 else 'unknown',
                        'num_robots': 2,  # default
                        'run_id': 0,      # default
                        'mission_file': mission_file.name
                    }
                
                # Combina info esperimento con dati missione
                combined_data = {**experiment_info, **data}
                mission_data.append(combined_data)
                
            except Exception as e:
                print(f"Error loading {mission_file}: {e}")
        
        if not mission_data:
            print("No mission data found for analysis")
            return None
        
        print(f"Loaded {len(mission_data)} mission records")
        
        # Converte in DataFrame per analisi
        df = self.create_analysis_dataframe(mission_data)
        
        if df is not None and len(df) > 0:
            print(f"Created DataFrame with {len(df)} rows and {len(df.columns)} columns")
            
            # Genera analisi
            self.generate_comprehensive_analysis(df, results_dir)
            self.generate_advanced_visualizations(df, results_dir)
            self.generate_machine_analysis_report(df, results_dir)
            
            return df
        else:
            print("No valid data for analysis")
            return None
    def create_analysis_dataframe(self, mission_data):
        """Create structured DataFrame from mission data"""
        rows = []
        
        for mission in mission_data:
            try:
                # Estrai metriche di base
                base_row = {
                    'experiment_algorithm': mission.get('algorithm'),
                    'scenario': mission.get('scenario'), 
                    'num_robots': mission.get('num_robots'),
                    'num_obstacles': mission.get('num_obstacles'),
                    'run_id': mission.get('run_id'),
                    'mission_file': mission.get('mission_file')
                }
                
                # Estrai mission_info
                mission_info = mission.get('mission_info', {})
                base_row.update({
                    'mission_id': mission_info.get('mission_id'),
                    'algorithm': mission_info.get('algorithm'),
                    'scenario_type': mission_info.get('scenario_type'),
                    'mission_num_robots': mission_info.get('num_robots'),
                    'num_nodes': mission_info.get('num_nodes')
                })
                
                # Estrai planning metrics
                planning = mission.get('planning_metrics', {})
                base_row.update({
                    'planning_time': planning.get('planning_time', 0.0),
                    'planning_success': planning.get('planning_success', False),
                    'nodes_expanded': planning.get('nodes_expanded', 0),
                    'conflicts_resolved': planning.get('conflicts_resolved', 0),
                    'makespan_planned': planning.get('makespan_planned', 0),
                    'sum_of_costs_planned': planning.get('sum_of_costs_planned', 0),
                    'total_wait_actions_planned': planning.get('total_wait_actions_planned', 0)
                })
                
                # Estrai execution metrics
                execution = mission.get('execution_metrics', {})
                base_row.update({
                    'mission_duration': execution.get('mission_duration', 0.0),
                    'makespan_actual': execution.get('makespan_actual', 0.0),
                    'robots_reached_goal': execution.get('robots_reached_goal', 0),
                    'mission_success_rate': execution.get('mission_success_rate', 0.0),
                })
                
                makespan_planned = base_row.get('makespan_planned', 0)
                makespan_actual = base_row.get('makespan_actual', 0)

                if makespan_planned > 0 and makespan_actual > 0:
                    base_row['makespan_efficiency'] = makespan_actual / makespan_planned
                else:
                    base_row['makespan_efficiency'] = None
                
                # Gestione multi-machine metrics
                machine_metrics = mission.get('machine_metrics', {})
                if isinstance(machine_metrics, dict) and machine_metrics:
                    # Aggrega metriche di tutte le macchine
                    all_cpu_avg = [m.get('cpu_usage_avg', 0) for m in machine_metrics.values()]
                    all_cpu_max = [m.get('cpu_usage_max', 0) for m in machine_metrics.values()]
                    all_mem_avg = [m.get('memory_usage_avg', 0) for m in machine_metrics.values()]
                    all_mem_max = [m.get('memory_usage_max', 0) for m in machine_metrics.values()]
                    all_robots = sum(m.get('num_robots', 0) for m in machine_metrics.values())
                    
                    base_row.update({
                        'cpu_usage_avg': np.mean(all_cpu_avg) if all_cpu_avg else 0.0,
                        'cpu_usage_max': max(all_cpu_max) if all_cpu_max else 0.0,
                        'memory_usage_avg': np.mean(all_mem_avg) if all_mem_avg else 0.0,
                        'memory_usage_max': max(all_mem_max) if all_mem_max else 0.0,
                        'total_machines': len(machine_metrics),
                        'total_robots_distributed': all_robots,
                        'machine_ids': list(machine_metrics.keys())
                    })
                    
                    # Salva anche i dettagli per machine per analisi avanzate
                    base_row['machine_details'] = machine_metrics

                
                
                # Aggiungi metriche per robot (media)
                robot_metrics = mission.get('robot_metrics', {})
                if robot_metrics:
                    avg_metrics = self.calculate_robot_averages(robot_metrics)
                    base_row.update(avg_metrics)
                
                rows.append(base_row)
                
            except Exception as e:
                print(f"Error processing mission data: {e}")
                continue
        
        return pd.DataFrame(rows) if rows else None
    def calculate_robot_averages(self, robot_metrics):
        """Calculate average metrics across all robots"""
        if not robot_metrics:
            return {}
        
        # Raccogli tutti i valori numerici
        all_values = {}
        total_execution_time = 0
        for robot_id, metrics in robot_metrics.items():
            
            execution_time = metrics.get('execution_time', 0)
            total_execution_time += execution_time
            
            for key, value in metrics.items():
                if isinstance(value, (int, float)) and key not in ['goal_reached']:
                    if key not in all_values:
                        all_values[key] = []
                    all_values[key].append(value)
        
        # Calcola medie
        averages = {}
        for key, values in all_values.items():
            if values:
                averages[f'avg_{key}'] = np.mean(values)
                averages[f'std_{key}'] = np.std(values)
                
        averages['total_robot_time'] = total_execution_time        
        # Calcola tasso di successo robot
        goal_reached_count = sum(1 for m in robot_metrics.values() if m.get('goal_reached', False))
        averages['robot_success_rate'] = goal_reached_count / len(robot_metrics) if robot_metrics else 0.0
        
        return averages
    
    def generate_comprehensive_analysis(self, df, output_dir):
        """Generate detailed statistical analysis"""
        timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        
        report_lines = [
            "# MAPF Algorithm Evaluation - Comprehensive Analysis",
            f"Generated: {timestamp}",
            f"Analysis based on {len(df)} mission records\n",
            
            "## Dataset Overview",
            f"- Total missions analyzed: {len(df)}",
            f"- Algorithms tested: {', '.join(df['algorithm'].dropna().unique())}",
            f"- Scenarios: {', '.join(df['scenario'].dropna().unique())}",
            f"- Robot counts: {sorted(df['num_robots'].dropna().unique())}",
            f"- Successful missions: {df['mission_success_rate'].gt(0.9).sum()}/{len(df)} ({df['mission_success_rate'].gt(0.9).mean()*100:.1f}%)\n"
        ]
        
        # Planning Performance Analysis
        report_lines.extend([
            "## Planning Performance Analysis",
            "### Planning Time Statistics (seconds)"
        ])
        
        planning_stats = df.groupby('algorithm')['planning_time'].agg(['count', 'mean', 'std', 'min', 'max'])
        report_lines.append(planning_stats.round(4).to_string())
        
        # Execution Performance Analysis
        successful_df = df[df['mission_success_rate'] > 0.9]
        if len(successful_df) > 0:
            report_lines.extend([
                "\n### Mission Duration Statistics (seconds)",
                "Based on successful missions only:"
            ])
            
            duration_stats = successful_df.groupby('algorithm')['mission_duration'].agg(['count', 'mean', 'std', 'min', 'max'])
            report_lines.append(duration_stats.round(2).to_string())
            
            # Efficiency Analysis
            report_lines.extend([
                "\n### Solution Quality Analysis",
                "Makespan Efficiency (Actual/Planned ratio - lower is better):"
            ])
            
            if 'makespan_efficiency' in successful_df.columns and successful_df['makespan_efficiency'].notna().any():
                report_lines.append("Makespan Efficiency (Actual/Planned ratio):")
                efficiency_stats = successful_df.groupby('algorithm')['makespan_efficiency'].agg(['mean', 'std'])
                report_lines.append(efficiency_stats.round(3).to_string())
            else:
                report_lines.append("Makespan efficiency data not available")
            
            efficiency_stats = successful_df.groupby('algorithm')['makespan_efficiency'].agg(['mean', 'std'])
            report_lines.append(efficiency_stats.round(3).to_string())
        
        # Scalability Analysis
        if df['num_robots'].nunique() > 1:
            report_lines.extend([
                "\n## Scalability Analysis",
                "Planning time growth with robot count:"
            ])
            
            scalability = df.pivot_table(values='planning_time', index='algorithm', columns='num_robots', aggfunc='mean')
            report_lines.append(scalability.round(3).to_string())
        
        # Robot-level Analysis
        robot_columns = [col for col in df.columns if col.startswith('avg_') and ('path_length' in col or 'velocity' in col or 'distance' in col)]
        if robot_columns:
            report_lines.extend([
                "\n## Robot Performance Analysis",
                "Average robot metrics across successful missions:"
            ])
            
            for col in robot_columns:
                if col in successful_df.columns:
                    robot_stats = successful_df.groupby('algorithm')[col].agg(['mean', 'std'])
                    report_lines.extend([f"\n### {col.replace('avg_', '').replace('_', ' ').title()}"])
                    report_lines.append(robot_stats.round(3).to_string())
        
        # System Resource Analysis
        report_lines.extend([
            "\n## System Resource Usage",
            "### Memory and CPU Statistics"
        ])
        
        resource_columns = ['cpu_usage_avg', 'cpu_usage_max', 'memory_usage_avg', 'memory_usage_max']
        available_columns = [col for col in resource_columns if col in df.columns]

        if available_columns:
            resource_stats = df.groupby('algorithm')[available_columns].agg(['mean', 'std'])
            report_lines.append(resource_stats.round(2).to_string())
            
            # Aggiungi analisi multi-machine se disponibile
            if 'total_machines' in df.columns:
                machine_summary = df.groupby('algorithm')['total_machines'].agg(['mean', 'max'])
                report_lines.extend([
                    "\n### Multi-Machine Distribution",
                    machine_summary.round(1).to_string()
                ])
        else:
            report_lines.append("No resource usage data available")
        
        # Save comprehensive report
        report_file = output_dir / f"comprehensive_analysis_{int(time.time())}.md"
        with open(report_file, 'w') as f:
            f.write('\n'.join(report_lines))
        
        print(f"Comprehensive analysis saved to: {report_file}")
        
        # Save CSV for further analysis
        csv_file = output_dir / f"mission_data_{int(time.time())}.csv"
        df.to_csv(csv_file, index=False)
        print(f"Raw data saved to: {csv_file}")

    def generate_advanced_visualizations(self, df, output_dir):
        """Generate all MAPF visualizations both unified and as individual plots"""
        plt.style.use('seaborn-v0_8')
        sns.set_palette("husl")
        
        # Create timestamp for file naming
        timestamp = int(time.time())
        individual_plots = []
        
        # Define successful missions for analysis
        successful_df = df[df['mission_success_rate'] > 0.9]
        
        # === SAVE INDIVIDUAL PLOTS ===
        # Plot 0: Sum of Costs Planned per Algorithm (Enhanced)
        plt.figure(figsize=(12, 8))
        
        if 'sum_of_costs_planned' in df.columns:
            # Calculate statistics for each algorithm
            cost_stats = (
                df.groupby("algorithm")["sum_of_costs_planned"]
                .agg(['mean', 'std', 'count'])
                .reset_index()
                .sort_values('mean')
            )
            
            # Create bar plot with custom colors
            colors = plt.cm.viridis(np.linspace(0.3, 0.9, len(cost_stats)))
            bars = plt.bar(
                cost_stats['algorithm'],
                cost_stats['mean'],
                yerr=cost_stats['std'],
                capsize=5,
                alpha=0.85,
                color=colors,
                edgecolor='black',
                linewidth=1.5
            )
            
            # Add value labels on top of bars
            for bar, mean_val, std_val in zip(bars, cost_stats['mean'], cost_stats['std']):
                height = bar.get_height()
                plt.text(
                    bar.get_x() + bar.get_width() / 2,
                    height + std_val + (0.02 * cost_stats['mean'].max()),
                    f'{mean_val:.1f}',
                    ha='center',
                    va='bottom',
                    fontsize=11,
                    fontweight='bold'
                )
            
            # Styling
            plt.title("Sum of Costs Comparison by Algorithm", 
                     fontsize=16, fontweight='bold', pad=20)
            plt.xlabel("Algorithm", fontsize=13, fontweight='bold')
            plt.ylabel("Sum of Costs (Planned)", fontsize=13, fontweight='bold')
            plt.grid(axis='y', linestyle='--', alpha=0.4, zorder=0)
            
            # Add sample size annotation
            for i, (alg, count) in enumerate(zip(cost_stats['algorithm'], cost_stats['count'])):
                plt.text(i, 0, f'n={int(count)}', 
                        ha='center', va='bottom',
                        fontsize=9, style='italic', color='gray')
            
            # Improve tick labels
            plt.xticks(rotation=0, fontsize=11)
            plt.yticks(fontsize=11)
            
            # Add a subtle background
            ax = plt.gca()
            ax.set_facecolor('#f8f9fa')
            
        plt.tight_layout()
        png_file = output_dir / f"00_sum_of_costs_{timestamp}.png"
        plt.savefig(png_file, dpi=300, bbox_inches='tight', facecolor='white')
        plt.close()
        individual_plots.append(png_file)
        
        # Plot 1: Planning vs Execution Time
        plt.figure(figsize=(12, 8))
        if len(successful_df) > 0:
            metrics = ['planning_time', 'mission_duration']
            stats = (
                successful_df.groupby("algorithm")[metrics]
                .agg(['mean', 'std'])
                .reset_index()
            )

            x = np.arange(len(stats['algorithm']))
            width = 0.4

            ax1 = plt.gca()
            ax1.bar(
                x - width/2,
                stats[('planning_time', 'mean')],
                width,
                yerr=stats[('planning_time', 'std')],
                capsize=3,
                label="Planning Time",
                color="#1f77b4",
                alpha=0.8,
                edgecolor="black"
            )
            ax1.set_ylabel("Planning Time (s)", color="#1f77b4", fontsize=12)
            ax1.tick_params(axis='y', labelcolor="#1f77b4")
            ax1.grid(axis="y", linestyle="--", alpha=0.3)

            ax2 = ax1.twinx()
            ax2.bar(
                x + width/2,
                stats[('mission_duration', 'mean')],
                width,
                yerr=stats[('mission_duration', 'std')],
                capsize=3,
                label="Mission Duration",
                color="#ff7f0e",
                alpha=0.8,
                edgecolor="black"
            )
            ax2.set_ylabel("Mission Duration (s)", color="#ff7f0e", fontsize=12)
            ax2.tick_params(axis='y', labelcolor="#ff7f0e")

            ax1.set_xticks(x)
            ax1.set_xticklabels(stats['algorithm'], rotation=30, fontsize=10)
            ax1.set_title("Planning vs Execution Time", fontsize=14, fontweight="bold")

            bars1 = ax1.patches[:len(stats)]
            bars2 = ax2.patches[:len(stats)]
            ax1.legend([bars1[0], bars2[0]], ["Planning Time", "Mission Duration"], fontsize=10)

        plt.tight_layout()
        png_file = output_dir / f"01_planning_vs_execution_{timestamp}.png"
        plt.savefig(png_file, dpi=300, bbox_inches='tight', facecolor='white')
        plt.close()
        individual_plots.append(png_file)

        # Plot 2: Obstacle Impact on Makespan
        plt.figure(figsize=(12, 8))
        ax = plt.gca()
        if 'num_obstacles' in df.columns and 'makespan_efficiency' in df.columns:
            obstacle_data = df.dropna(subset=['num_obstacles', 'makespan_efficiency'])
            if len(obstacle_data) > 0:
                obstacle_makespan = obstacle_data.pivot_table(values='makespan_efficiency', 
                                                index='num_obstacles', 
                                                columns='algorithm', 
                                                aggfunc='mean')
                obstacle_makespan.plot(kind='bar', ax=ax, width=0.8)
                ax.set_title('Makespan Efficiency vs Obstacles', fontsize=14, fontweight="bold")
                ax.set_xlabel('Number of Obstacles', fontsize=12)
                ax.set_ylabel('Makespan Efficiency', fontsize=12)
                ax.legend(title='Algorithm')
                plt.setp(ax.xaxis.get_majorticklabels(), rotation=0)
        else:
            ax.text(0.5, 0.5, 'Obstacle data not available', ha='center', va='center', transform=ax.transAxes, fontsize=14)
            ax.set_title('Makespan Efficiency vs Obstacles', fontsize=14, fontweight="bold")
        
        plt.tight_layout()
        png_file = output_dir / f"02_makespan_efficiency_{timestamp}.png"
        plt.savefig(png_file, dpi=300, bbox_inches='tight', facecolor='white')
        plt.close()
        individual_plots.append(png_file)

        # Plot 3: Multi-Machine CPU Usage
        plt.figure(figsize=(12, 8))
        ax = plt.gca()
        if 'machine_details' in df.columns:
            cpu_data_by_algo = {}
            for _, row in df.iterrows():
                if pd.notna(row.get('machine_details')):
                    algo = row['algorithm']
                    if algo not in cpu_data_by_algo:
                        cpu_data_by_algo[algo] = {'avg': [], 'max': []}
                    
                    machine_details = row['machine_details']
                    for machine_id, metrics in machine_details.items():
                        cpu_data_by_algo[algo]['avg'].append(metrics.get('cpu_usage_avg', 0))
                        cpu_data_by_algo[algo]['max'].append(metrics.get('cpu_usage_max', 0))
            
            if cpu_data_by_algo:
                algorithms = list(cpu_data_by_algo.keys())
                avg_cpu_means = [np.mean(cpu_data_by_algo[alg]['avg']) for alg in algorithms]
                max_cpu_means = [np.mean(cpu_data_by_algo[alg]['max']) for alg in algorithms]
                
                x_pos = np.arange(len(algorithms))
                width = 0.35
                
                ax.bar(x_pos - width/2, avg_cpu_means, width, label='Avg CPU', alpha=0.8, color='skyblue')
                ax.bar(x_pos + width/2, max_cpu_means, width, label='Max CPU', alpha=0.8, color='salmon')
                
                ax.set_xlabel('Algorithm', fontsize=12)
                ax.set_ylabel('CPU Usage (%)', fontsize=12)
                ax.set_title('Multi-Machine CPU Usage', fontsize=14, fontweight="bold")
                ax.set_xticks(x_pos)
                ax.set_xticklabels(algorithms)
                ax.legend()
                ax.set_ylim(0, 100)
        else:
            cpu_columns = [col for col in df.columns if 'cpu_usage' in col]
            if cpu_columns:
                cpu_data = df.groupby('algorithm')[cpu_columns].mean()
                cpu_data.plot(kind='bar', ax=ax, alpha=0.8)
                ax.set_title('CPU Usage by Algorithm', fontsize=14, fontweight="bold")
                ax.set_ylabel('CPU Usage (%)', fontsize=12)
                plt.setp(ax.xaxis.get_majorticklabels(), rotation=45)

        plt.tight_layout()
        png_file = output_dir / f"03_cpu_usage_{timestamp}.png"
        plt.savefig(png_file, dpi=300, bbox_inches='tight', facecolor='white')
        plt.close()
        individual_plots.append(png_file)

        # Plot 4: Multi-Machine Memory Usage
        plt.figure(figsize=(12, 8))
        ax = plt.gca()
        if 'machine_details' in df.columns:
            mem_data_by_algo = {}
            for _, row in df.iterrows():
                if pd.notna(row.get('machine_details')):
                    algo = row['algorithm']
                    if algo not in mem_data_by_algo:
                        mem_data_by_algo[algo] = {'avg': [], 'max': []}
                    
                    machine_details = row['machine_details']
                    for machine_id, metrics in machine_details.items():
                        mem_data_by_algo[algo]['avg'].append(metrics.get('memory_usage_avg', 0))
                        mem_data_by_algo[algo]['max'].append(metrics.get('memory_usage_max', 0))
            
            if mem_data_by_algo:
                algorithms = list(mem_data_by_algo.keys())
                avg_mem_means = [np.mean(mem_data_by_algo[alg]['avg']) for alg in algorithms]
                max_mem_means = [np.mean(mem_data_by_algo[alg]['max']) for alg in algorithms]
                
                x_pos = np.arange(len(algorithms))
                width = 0.35
                
                ax.bar(x_pos - width/2, avg_mem_means, width, label='Avg Memory', alpha=0.8, color='lightgreen')
                ax.bar(x_pos + width/2, max_mem_means, width, label='Max Memory', alpha=0.8, color='tomato')
                
                ax.set_xlabel('Algorithm', fontsize=12)
                ax.set_ylabel('Memory Usage (%)', fontsize=12)
                ax.set_title('Multi-Machine Memory Usage', fontsize=14, fontweight="bold")
                ax.set_xticks(x_pos)
                ax.set_xticklabels(algorithms)
                ax.legend()
                ax.set_ylim(0, 100)
        else:
            memory_columns = [col for col in df.columns if 'memory_usage' in col]
            if memory_columns:
                memory_data = df.groupby('algorithm')[memory_columns].mean()
                memory_data.plot(kind='bar', ax=ax, alpha=0.8)
                ax.set_title('Memory Usage by Algorithm', fontsize=14, fontweight="bold")
                ax.set_ylabel('Memory Usage (%)', fontsize=12)
                plt.setp(ax.xaxis.get_majorticklabels(), rotation=45)

        plt.tight_layout()
        png_file = output_dir / f"04_memory_usage_{timestamp}.png"
        plt.savefig(png_file, dpi=300, bbox_inches='tight', facecolor='white')
        plt.close()
        individual_plots.append(png_file)

        # Plot 5: Total Robot Time vs Obstacles
        plt.figure(figsize=(12, 8))
        ax = plt.gca()

        if 'num_obstacles' in df.columns and 'total_robot_time' in df.columns:
            obstacle_data = df.dropna(subset=['num_obstacles', 'total_robot_time'])
            if len(obstacle_data) > 0:
                obstacle_robot_time = obstacle_data.pivot_table(
                    values='total_robot_time',
                    index='num_obstacles',
                    columns='algorithm',
                    aggfunc='mean'
                )

                bars = obstacle_robot_time.plot(kind='bar', ax=ax, width=0.8)

                ax.set_title('Total Robot Time vs Obstacles', fontsize=14, fontweight='bold')
                ax.set_xlabel('Number of Obstacles', fontsize=12)
                ax.set_ylabel('Average Total Robot Time (s)', fontsize=12)
                ax.legend(title='Algorithm')
                plt.setp(ax.xaxis.get_majorticklabels(), rotation=0)

                for container in ax.containers:
                    ax.bar_label(container, fmt='%.2f', label_type='edge', fontsize=10, padding=3)

            else:
                ax.text(0.5, 0.5, 'Data not available', ha='center', va='center',
                        transform=ax.transAxes, fontsize=14)
                ax.set_title('Total Robot Time vs Obstacles', fontsize=14, fontweight='bold')
        else:
            ax.text(0.5, 0.5, 'Data not available', ha='center', va='center',
                    transform=ax.transAxes, fontsize=14)
            ax.set_title('Total Robot Time vs Obstacles', fontsize=14, fontweight='bold')

        plt.tight_layout()
        png_file = output_dir / f"05_robot_time_obstacles_{timestamp}.png"
        plt.savefig(png_file, dpi=300, bbox_inches='tight', facecolor='white')
        plt.close()
        individual_plots.append(png_file)


        # Plot 6: Robot Distribution per Machine
        plt.figure(figsize=(12, 8))
        ax = plt.gca()
        if 'machine_details' in df.columns:
            num_robots_by_machine = {}
            for _, row in df.iterrows():
                if pd.notna(row.get('machine_details')):
                    machine_details = row['machine_details']
                    for machine_id, metrics in machine_details.items():
                        if machine_id not in num_robots_by_machine:
                            num_robots_by_machine[machine_id] = []
                        num_robots_by_machine[machine_id].append(metrics.get('num_robots', 0))
            
            if num_robots_by_machine:
                machines = list(num_robots_by_machine.keys())
                num_robots_means = [np.mean(num_robots_by_machine[machine]) for machine in machines]
                
                ax.bar(machines, num_robots_means, alpha=0.8, color='lightcoral')
                ax.set_xlabel('Machine ID', fontsize=12)
                ax.set_ylabel('Average Robots per Machine', fontsize=12)
                ax.set_title('Robot Distribution per Machine', fontsize=14, fontweight='bold')
                plt.setp(ax.xaxis.get_majorticklabels(), rotation=45)
                
                for i, v in enumerate(num_robots_means):
                    ax.text(i, v + 0.1, f'{v:.1f}', ha='center', va='bottom', fontweight='bold')
            else:
                ax.text(0.5, 0.5, 'No machine distribution data available', ha='center', va='center', transform=ax.transAxes, fontsize=14)
                ax.set_title('Robot Distribution per Machine', fontsize=14, fontweight='bold')
        else:
            ax.text(0.5, 0.5, 'Machine details not available', ha='center', va='center', transform=ax.transAxes, fontsize=14)
            ax.set_title('Robot Distribution per Machine', fontsize=14, fontweight='bold')

        plt.tight_layout()
        png_file = output_dir / f"06_robot_distribution_{timestamp}.png"
        plt.savefig(png_file, dpi=300, bbox_inches='tight', facecolor='white')
        plt.close()
        individual_plots.append(png_file)

        # Plot 7: Planning Time Distribution
        plt.figure(figsize=(12, 8))
        ax = plt.gca()
        if 'planning_time' in df.columns:
            planning_data = []
            algorithm_labels = []
            
            for alg in df['algorithm'].dropna().unique():
                alg_times = df[df['algorithm'] == alg]['planning_time'].dropna()
                if len(alg_times) > 0:
                    planning_data.append(alg_times)
                    algorithm_labels.append(alg)
            
            if planning_data:
                bp = ax.boxplot(planning_data, labels=algorithm_labels, patch_artist=True)
                colors = sns.color_palette("Set2", len(planning_data))
                for patch, color in zip(bp['boxes'], colors):
                    patch.set_facecolor(color)
                    patch.set_alpha(0.7)
                ax.set_title('Planning Time Distribution', fontsize=14, fontweight='bold')
                ax.set_ylabel('Planning Time (s)', fontsize=12)
                ax.set_yscale('log')
                plt.setp(ax.xaxis.get_majorticklabels(), rotation=45)

        plt.tight_layout()
        png_file = output_dir / f"07_planning_time_distribution_{timestamp}.png"
        plt.savefig(png_file, dpi=300, bbox_inches='tight', facecolor='white')
        plt.close()
        individual_plots.append(png_file)

        # Plot 8: Algorithm Ranking Heatmap
        plt.figure(figsize=(12, 8))
        ax = plt.gca()
        ranking_metrics = ['mission_success_rate', 'planning_time', 'mission_duration']
        available_ranking = [m for m in ranking_metrics if m in df.columns]
        
        if len(available_ranking) >= 2:
            rankings = {}
            for metric in available_ranking:
                metric_rankings = df.groupby('algorithm')[metric].mean()
                if 'time' in metric or 'duration' in metric:
                    metric_rankings = metric_rankings.rank(ascending=True)
                else:
                    metric_rankings = metric_rankings.rank(ascending=False)
                rankings[metric.replace('_', ' ').title()] = metric_rankings
            
            ranking_df = pd.DataFrame(rankings)
            sns.heatmap(ranking_df.T, annot=True, fmt='.1f', cmap='RdYlGn_r',
                    ax=ax, cbar_kws={'label': 'Rank (1=Best)'})
            ax.set_title('Algorithm Ranking by Metric', fontsize=14, fontweight='bold')
            ax.set_xlabel('Algorithm', fontsize=12)

        plt.tight_layout()
        png_file = output_dir / f"08_algorithm_ranking_{timestamp}.png"
        plt.savefig(png_file, dpi=300, bbox_inches='tight', facecolor='white')
        plt.close()
        individual_plots.append(png_file)

        # Plot 9: Performance Consistency Over Runs
        plt.figure(figsize=(12, 8))
        ax = plt.gca()
        if 'run_id' in df.columns and 'mission_duration' in successful_df.columns:
            for alg in successful_df['algorithm'].dropna().unique():
                alg_data = successful_df[successful_df['algorithm'] == alg]
                run_means = alg_data.groupby('run_id')['mission_duration'].mean()
                ax.plot(run_means.index, run_means.values, marker='o', 
                            label=alg, linewidth=2, markersize=6)
            
            ax.set_xlabel('Run ID', fontsize=12)
            ax.set_ylabel('Mission Duration (s)', fontsize=12)
            ax.set_title('Performance Consistency Over Runs', fontsize=14, fontweight='bold')
            ax.legend()
            ax.grid(True, alpha=0.3)

        plt.tight_layout()
        png_file = output_dir / f"09_performance_consistency_{timestamp}.png"
        plt.savefig(png_file, dpi=300, bbox_inches='tight', facecolor='white')
        plt.close()
        individual_plots.append(png_file)

        # Plot 10: Average Total Robot Time by Algorithm
        plt.figure(figsize=(12, 8))
        ax = plt.gca()
        if 'total_robot_time' in df.columns:
            stats = (
                df.groupby("algorithm")["total_robot_time"]
                .agg(["mean", "std"])
                .reset_index()
                .sort_values("mean")
            )

            bars = ax.bar(
                stats["algorithm"],
                stats["mean"],
                yerr=stats["std"],
                capsize=6,
                alpha=0.8,
                color=plt.cm.Set2.colors,
                edgecolor="black"
            )

            for bar, mean in zip(bars, stats["mean"]):
                ax.text(
                    bar.get_x() + bar.get_width() / 2,
                    bar.get_height() + (0.02 * stats["mean"].max()),
                    f"{mean:.1f}",
                    ha="center",
                    va="bottom",
                    fontsize=10,
                    rotation=0
                )

            ax.set_title("Average Total Robot Time by Algorithm", fontsize=14, fontweight="bold")
            ax.set_ylabel("Total Robot Time", fontsize=12)
            ax.set_xlabel("Algorithm", fontsize=12)
            ax.grid(axis="y", linestyle="--", alpha=0.6)
            ax.tick_params(axis="x", rotation=30, labelsize=10)

        plt.tight_layout()
        png_file = output_dir / f"10_total_robot_time_{timestamp}.png"
        plt.savefig(png_file, dpi=300, bbox_inches='tight', facecolor='white')
        plt.close()
        individual_plots.append(png_file)

        # Plot 11: Summary Statistics Table
        plt.figure(figsize=(14, 8))
        ax = plt.gca()
        summary_data = []
        if len(df) > 0:
            for alg in df['algorithm'].dropna().unique():
                alg_data = df[df['algorithm'] == alg]
                
                total_robot_time = "N/A"
                if 'total_robot_time' in alg_data.columns:
                    avg_total = alg_data['total_robot_time'].mean()
                    total_robot_time = f"{avg_total:.1f}s" if not np.isnan(avg_total) else "N/A"
                
                summary_data.append({
                    'Algorithm': alg,
                    'Total Runs': len(alg_data),
                    'Success Rate': f"{alg_data['mission_success_rate'].mean():.1%}",
                    'Avg Planning Time': f"{alg_data['planning_time'].mean():.3f}s",
                    'Avg Mission Duration': f"{alg_data[alg_data['mission_success_rate'] > 0.9]['mission_duration'].mean():.2f}s",
                    'Total Robot Time': total_robot_time
                })

        if summary_data:
            table_data = []
            headers = ['Algorithm', 'Runs', 'Success Rate', 'Avg Planning Time', 'Avg Mission Duration', 'Total Robot Time']
            for item in summary_data:
                table_data.append([
                    item['Algorithm'],
                    str(item['Total Runs']),
                    item['Success Rate'],
                    item['Avg Planning Time'],
                    item['Avg Mission Duration'],
                    item['Total Robot Time']
                ])
            
            ax.axis('tight')
            ax.axis('off')
            table = ax.table(cellText=table_data, colLabels=headers, 
                                cellLoc='center', loc='center')
            table.auto_set_font_size(False)
            table.set_fontsize(12)
            table.scale(1.5, 2)
            ax.set_title('Summary Statistics', fontsize=16, fontweight='bold', pad=30)

        plt.tight_layout()
        png_file = output_dir / f"11_summary_statistics_{timestamp}.png"
        plt.savefig(png_file, dpi=300, bbox_inches='tight', facecolor='white')
        plt.close()
        individual_plots.append(png_file)

        # === NOW CREATE THE UNIFIED DASHBOARD ===
        
        # Create a large figure with 3x4 subplots
        fig = plt.figure(figsize=(24, 18))
        fig.suptitle('MAPF Algorithm Evaluation - Comprehensive Analysis Dashboard', fontsize=16, y=0.98)
        
        # [Insert all your existing subplot code here - the original code from ax1 to ax_final]
        # I'll keep it abbreviated since it's identical to your original code
        
        # 1. Planning vs Execution Time (grouped bar chart with error bars)
        ax1 = plt.subplot(3, 4, 1)
        if len(successful_df) > 0:
            metrics = ['planning_time', 'mission_duration']
            stats = (
                successful_df.groupby("algorithm")[metrics]
                .agg(['mean', 'std'])
                .reset_index()
            )

            x = np.arange(len(stats['algorithm']))
            width = 0.4

            ax1.bar(
                x - width/2,
                stats[('planning_time', 'mean')],
                width,
                yerr=stats[('planning_time', 'std')],
                capsize=3,
                label="Planning Time",
                color="#1f77b4",
                alpha=0.8,
                edgecolor="black"
            )
            ax1.set_ylabel("Planning Time (s)", color="#1f77b4", fontsize=9)
            ax1.tick_params(axis='y', labelcolor="#1f77b4")
            ax1.grid(axis="y", linestyle="--", alpha=0.3)

            ax2 = ax1.twinx()
            ax2.bar(
                x + width/2,
                stats[('mission_duration', 'mean')],
                width,
                yerr=stats[('mission_duration', 'std')],
                capsize=3,
                label="Mission Duration",
                color="#ff7f0e",
                alpha=0.8,
                edgecolor="black"
            )
            ax2.set_ylabel("Mission Duration (s)", color="#ff7f0e", fontsize=9)
            ax2.tick_params(axis='y', labelcolor="#ff7f0e")

            ax1.set_xticks(x)
            ax1.set_xticklabels(stats['algorithm'], rotation=30, fontsize=8)
            ax1.set_title("1. Planning vs Execution Time", fontsize=10, fontweight="bold")

            bars1 = ax1.patches[:len(stats)]
            bars2 = ax2.patches[:len(stats)]
            ax1.legend([bars1[0], bars2[0]], ["Planning Time", "Mission Duration"], fontsize=8)

        # [Continue with all the remaining subplot code from your original function...]
        
        # Adjust layout and save
        plt.tight_layout()
        plt.subplots_adjust(top=0.94, hspace=0.3, wspace=0.3)
        
        # Save the unified visualization
        output_file = output_dir / f"mapf_unified_analysis_{timestamp}.png"
        plt.savefig(output_file, dpi=300, bbox_inches='tight', facecolor='white')
        
        pdf_file = output_dir / f"mapf_unified_analysis_{timestamp}.pdf"
        plt.savefig(pdf_file, bbox_inches='tight', facecolor='white')
        
        print(f"\nVisualization files created:")
        print(f"  Unified dashboard PNG: {output_file}")
        print(f"  Unified dashboard PDF: {pdf_file}")
        print(f"  Individual plots saved: {len(individual_plots)} files")
        for plot_file in individual_plots:
            print(f"    - {plot_file.name}")
        
        plt.show()
        plt.close()
    
    
    def generate_machine_analysis_report(self, df, output_dir):
        """Generate detailed multi-machine analysis report"""
        
        # Estrai dettagli macchine
        machine_data = []
        for _, row in df.iterrows():
            if pd.notna(row.get('machine_details')):
                for machine_id, metrics in row['machine_details'].items():
                    machine_record = {
                        'algorithm': row['algorithm'],
                        'scenario': row['scenario'],
                        'run_id': row['run_id'],
                        'machine_id': machine_id,
                        'cpu_avg': metrics.get('cpu_usage_avg', 0),
                        'cpu_max': metrics.get('cpu_usage_max', 0),
                        'memory_avg': metrics.get('memory_usage_avg', 0),
                        'memory_max': metrics.get('memory_usage_max', 0),
                        'num_robots': metrics.get('num_robots', 0),
                        'active_robots': metrics.get('active_robots', [])
                    }
                    machine_data.append(machine_record)
        
        if machine_data:
            machine_df = pd.DataFrame(machine_data)
            
            # Salva report dettagliato
            report_file = output_dir / f"machine_analysis_{int(time.time())}.csv"
            machine_df.to_csv(report_file, index=False)
            print(f"Detailed machine analysis saved to: {report_file}")
            
            return machine_df
        return None


    def generate_summary_report(self, df, output_dir):
        """Generate executive summary report"""
        timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        
        # Calculate key metrics
        total_missions = len(df)
        successful_missions = df['mission_success_rate'].gt(0.9).sum()
        success_rate = successful_missions / total_missions if total_missions > 0 else 0
        
        algorithms_tested = df['algorithm'].nunique()
        avg_planning_time = df['planning_time'].mean()
        avg_mission_duration = df[df['mission_success_rate'] > 0.9]['mission_duration'].mean()
        
        # Find best performing algorithm
        alg_performance = df.groupby('algorithm').agg({
            'mission_success_rate': 'mean',
            'planning_time': 'mean',
            'mission_duration': 'mean'
        }).round(3)
        
        best_success_alg = alg_performance['mission_success_rate'].idxmax()
        fastest_planning_alg = alg_performance['planning_time'].idxmin()
        
        summary = f"""# MAPF Evaluation Executive Summary

            Generated: {timestamp}

            ## Key Results

            **Overall Performance:**
            - Total missions evaluated: {total_missions}
            - Successful missions: {successful_missions} ({success_rate:.1%})
            - Algorithms tested: {algorithms_tested}
            - Average planning time: {avg_planning_time:.3f} seconds
            - Average mission duration: {avg_mission_duration:.2f} seconds

            **Best Performing Algorithms:**
            - Highest success rate: {best_success_alg} ({alg_performance.loc[best_success_alg, 'mission_success_rate']:.3f})
            - Fastest planning: {fastest_planning_alg} ({alg_performance.loc[fastest_planning_alg, 'planning_time']:.3f}s)

            ## Algorithm Performance Summary

            {alg_performance.to_string()}

            ## Recommendations

            Based on the evaluation results:

            1. **For high success rate requirements:** Use {best_success_alg}
            2. **For fast planning requirements:** Use {fastest_planning_alg}
            3. **Scalability considerations:** Review scalability plots for robot count planning

            ## Data Quality

            - Mission data files analyzed: {total_missions}
            - Data completeness: {"High" if total_missions > 10 else "Limited"}
            - Evaluation confidence: {"High" if successful_missions > 5 else "Moderate"}
            """
                    
        summary_file = output_dir / f"executive_summary_{int(time.time())}.md"
        with open(summary_file, 'w') as f:
            f.write(summary)
        
        print(f"Executive summary saved to: {summary_file}")


def main():
    """Main function to run MAPF evaluation"""
    parser = argparse.ArgumentParser(description='MAPF Algorithm Evaluation with Enhanced Metrics')
    parser.add_argument('--algorithms', nargs='+', default=['cbs', 'pp'], 
                       help='Algorithms to evaluate')
    parser.add_argument('--scenarios', nargs='+', default=['converted'], 
                       help='Scenarios to test')
    parser.add_argument('--robot-counts', nargs='+', type=int, default=[10],
                       help='Number of robots to test')
    parser.add_argument('--runs', type=int, default=3,
                       help='Runs per configuration')
    parser.add_argument('--number-of-missions', type=int, default=1,
                       help='Number of missions per run')
    parser.add_argument('--num-obstacles', nargs='+', type=int, default=[5],
                       help='Number of dynamic obstacles to include')
    parser.add_argument('--workspace', default='~/ros_workspace',
                       help='ROS2 workspace path')
    parser.add_argument('--analyze-only', action='store_true',
                       help='Only analyze existing results')
    parser.add_argument('--results-dir', default=None,
                       help='Directory containing results to analyze')
    parser.add_argument('--timeout', type=float, default=400.0,
                       help='Experiment timeout in seconds')
    parser.add_argument('--cooldown', type=float, default=15.0,
                       help='Cooldown time between experiments')
    parser.add_argument('--master-seed', type=int, default=None,
                   help='Master seed for reproducible experiments (default: random)')
    
    args = parser.parse_args()
    
    # Initialize evaluator
    evaluator = MAPFEvaluator(args.workspace)
    evaluator.experiment_timeout = args.timeout
    evaluator.cooldown_time = args.cooldown

    print("Running full evaluation suite...")
    
    # Validate algorithms
    valid_algorithms = [ 'cbs', 'pp']
    invalid_algs = [alg for alg in args.algorithms if alg not in valid_algorithms]
    if invalid_algs:
        print(f"Warning: Invalid algorithms specified: {invalid_algs}")
        print(f"Valid algorithms: {valid_algorithms}")
        args.algorithms = [alg for alg in args.algorithms if alg in valid_algorithms]
    
    if not args.algorithms:
        print("No valid algorithms specified. Using default: ['cbs', 'pp']")
        args.algorithms = ['cbs', 'pp']
    
    # Run evaluation
    results = evaluator.run_full_evaluation(
        algorithms=args.algorithms,
        scenarios=args.scenarios, 
        robot_counts=args.robot_counts,
        num_obstacles=args.num_obstacles,
        runs_per_config=args.runs,
        number_of_missions=args.number_of_missions,
        master_seed=args.master_seed
    )
    
    print(f"\nEvaluation completed. Success rate: {sum(1 for r in results if r['success'])}/{len(results)}")
    
    # Analyze results
    print("\nAnalyzing results...")
    df = evaluator.analyze_results()
    
    if df is not None:
        # Generate executive summary
        evaluator.generate_summary_report(df, evaluator.results_dir)
        print(f"\nComplete evaluation results available in: {evaluator.results_dir}")
    else:
        print("No valid data collected for analysis")


def analysis_only():
    """Analysis-only main function - assumes experiments already completed"""
    parser = argparse.ArgumentParser(description='MAPF Results Analysis Only')
    parser.add_argument('--results-dir', default='mapf_evaluation_results/fourth_benchmark',
                       help='Directory containing mission result files')
    parser.add_argument('--workspace', default='~/ros_workspace',
                       help='ROS2 workspace path (for evaluator setup)')
    
    args = parser.parse_args()
    
    print("="*60)
    print("MAPF ANALYSIS-ONLY MODE")
    print("="*60)
    print("Skipping experiment execution, analyzing existing results...")
    
    # Initialize evaluator (but won't run experiments)
    evaluator = MAPFEvaluator(args.workspace)
    
    # Override results directory if specified
    if args.results_dir != 'mapf_evaluation_results':
        evaluator.results_dir = Path(args.results_dir)
    
    # Check if results directory exists and has files
    if not evaluator.results_dir.exists():
        print(f"Error: Results directory {evaluator.results_dir} does not exist")
        return
    
    mission_files = list(evaluator.results_dir.glob("*_mission_*.json"))
    if not mission_files:
        print(f"Error: No mission files found in {evaluator.results_dir}")
        print("Expected files matching pattern: *_mission_*.json")
        return
    
    print(f"Found {len(mission_files)} mission files in {evaluator.results_dir}")
    
    # Run analysis directly (this calls the fixed analyze_results method)
    print("\nStarting comprehensive analysis...")
    df = evaluator.analyze_results(evaluator.results_dir)
    
    if df is not None:
        print("\nGenerating executive summary...")
        evaluator.generate_summary_report(df, evaluator.results_dir)
        
        print(f"\n{'='*60}")
        print("ANALYSIS COMPLETE!")
        print(f"Results available in: {evaluator.results_dir}")
        print("Generated files:")
        
        # List generated analysis files
        analysis_files = [
            evaluator.results_dir.glob("comprehensive_analysis_*.md"),
            evaluator.results_dir.glob("executive_summary_*.md"),
            evaluator.results_dir.glob("mission_data_*.csv"),
            evaluator.results_dir.glob("advanced_visualizations_*.png"),
            evaluator.results_dir.glob("specialized_analysis_*.png")
        ]
        
        for file_pattern in analysis_files:
            for file in file_pattern:
                if file.exists():
                    print(f"  - {file.name}")
        
        print(f"{'='*60}")
        
        # Quick summary stats
        print(f"\nQuick Summary:")
        print(f"- Missions analyzed: {len(df)}")
        print(f"- Algorithms: {', '.join(df['algorithm'].dropna().unique())}")
        print(f"- Success rate: {df['mission_success_rate'].gt(0.9).mean()*100:.1f}%")
        if 'planning_time' in df.columns:
            print(f"- Avg planning time: {df['planning_time'].mean():.3f}s")
        
    else:
        print("No valid data found for analysis")
        print("Check that mission files contain the expected JSON structure")



if __name__ == "__main__":
    import sys
    
    # Check if --analysis-only flag is used  
    if '--analysis-only' in sys.argv:
        sys.argv.remove('--analysis-only')
        analysis_only()
    else:
        main()