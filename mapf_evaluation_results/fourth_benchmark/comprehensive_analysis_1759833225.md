# MAPF Algorithm Evaluation - Comprehensive Analysis
Generated: 2025-10-07 12:33:45
Analysis based on 29 mission records

## Dataset Overview
- Total missions analyzed: 29
- Algorithms tested: pp, cbs
- Scenarios: converted
- Robot counts: [10]
- Successful missions: 29/29 (100.0%)

## Planning Performance Analysis
### Planning Time Statistics (seconds)
           count    mean     std     min     max
algorithm                                       
cbs           14  0.0422  0.0049  0.0335  0.0493
pp            15  0.0384  0.0077  0.0265  0.0509

### Mission Duration Statistics (seconds)
Based on successful missions only:
           count    mean    std     min     max
algorithm                                      
cbs           14  262.22  16.86  247.06  301.37
pp            15  285.57  31.67  251.26  378.31

### Solution Quality Analysis
Makespan Efficiency (Actual/Planned ratio - lower is better):
Makespan Efficiency (Actual/Planned ratio):
           mean    std
algorithm             
cbs        5.96  0.383
pp         6.49  0.720
           mean    std
algorithm             
cbs        5.96  0.383
pp         6.49  0.720

## Robot Performance Analysis
Average robot metrics across successful missions:

### Planned Path Length
           mean  std
algorithm           
cbs        15.7  0.0
pp         16.7  0.0

### Velocity
            mean    std
algorithm              
cbs        0.408  0.018
pp         0.403  0.019

### Total Distance
             mean    std
algorithm               
cbs        39.573  2.543
pp         43.615  3.928

## System Resource Usage
### Memory and CPU Statistics
          cpu_usage_avg        cpu_usage_max       memory_usage_avg       memory_usage_max      
                   mean    std          mean   std             mean   std             mean   std
algorithm                                                                                       
cbs               67.57  10.70         86.62  7.72             80.2  0.35            80.24  0.35
pp                69.24  11.05         87.51  8.28             80.4  0.47            80.45  0.47

### Multi-Machine Distribution
           mean  max
algorithm           
cbs         1.0    1
pp          1.0    1