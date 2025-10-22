# MAPF Algorithm Evaluation - Comprehensive Analysis
Generated: 2025-09-23 16:39:16
Analysis based on 12 mission records

## Dataset Overview
- Total missions analyzed: 12
- Algorithms tested: cbs, pp
- Scenarios: converted
- Robot counts: [8]
- Successful missions: 12/12 (100.0%)

## Planning Performance Analysis
### Planning Time Statistics (seconds)
           count    mean     std     min    max
algorithm                                      
cbs            6  0.0252  0.0035  0.0198  0.029
pp             6  0.0150  0.0025  0.0123  0.018

### Mission Duration Statistics (seconds)
Based on successful missions only:
           count    mean    std    min     max
algorithm                                     
cbs            6  118.12  19.89  98.97  147.68
pp             6  118.47  15.70  98.87  137.32

### Solution Quality Analysis
Makespan Efficiency (Actual/Planned ratio - lower is better):
Makespan Efficiency (Actual/Planned ratio):
            mean    std
algorithm              
cbs        5.906  0.995
pp         5.923  0.785
            mean    std
algorithm              
cbs        5.906  0.995
pp         5.923  0.785

## Robot Performance Analysis
Average robot metrics across successful missions:

### Planned Path Length
             mean  std
algorithm             
cbs        12.000  0.0
pp         12.625  0.0

### Velocity
            mean    std
algorithm              
cbs        0.426  0.014
pp         0.421  0.007

### Total Distance
             mean    std
algorithm               
cbs        27.702  2.797
pp         28.787  2.257

## System Resource Usage
### Memory and CPU Statistics
          cpu_usage_avg        cpu_usage_max        memory_usage_avg       memory_usage_max      
                   mean    std          mean    std             mean   std             mean   std
algorithm                                                                                        
cbs               59.10  17.14         77.03  16.00            75.59  0.81            75.66  0.82
pp                59.98  15.76         73.28  15.08            75.19  0.41            75.32  0.43

### Multi-Machine Distribution
           mean  max
algorithm           
cbs         1.0    1
pp          1.0    1