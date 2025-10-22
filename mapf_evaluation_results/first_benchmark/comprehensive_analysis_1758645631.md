# MAPF Algorithm Evaluation - Comprehensive Analysis
Generated: 2025-09-23 16:40:31
Analysis based on 24 mission records

## Dataset Overview
- Total missions analyzed: 24
- Algorithms tested: cbs, pp
- Scenarios: converted
- Robot counts: [4]
- Successful missions: 24/24 (100.0%)

## Planning Performance Analysis
### Planning Time Statistics (seconds)
           count    mean     std     min     max
algorithm                                       
cbs           12  0.0119  0.0022  0.0091  0.0160
pp            12  0.0054  0.0018  0.0036  0.0091

### Mission Duration Statistics (seconds)
Based on successful missions only:
           count   mean   std    min    max
algorithm                                  
cbs           12  74.87  4.66  71.26  83.25
pp            12  75.36  7.01  71.24  92.84

### Solution Quality Analysis
Makespan Efficiency (Actual/Planned ratio - lower is better):
Makespan Efficiency (Actual/Planned ratio):
            mean    std
algorithm              
cbs        6.239  0.388
pp         6.280  0.584
            mean    std
algorithm              
cbs        6.239  0.388
pp         6.280  0.584

## Robot Performance Analysis
Average robot metrics across successful missions:

### Planned Path Length
           mean  std
algorithm           
cbs         7.0  0.0
pp          7.5  0.0

### Velocity
            mean    std
algorithm              
cbs        0.441  0.020
pp         0.445  0.012

### Total Distance
             mean    std
algorithm               
cbs        19.158  2.216
pp         20.967  1.996

## System Resource Usage
### Memory and CPU Statistics
          cpu_usage_avg       cpu_usage_max       memory_usage_avg       memory_usage_max      
                   mean   std          mean   std             mean   std             mean   std
algorithm                                                                                      
cbs               41.56  5.01         48.07  5.63            64.55  0.65            64.64  0.68
pp                37.28  6.17         43.94  7.13            64.54  0.73            64.66  0.74

### Multi-Machine Distribution
           mean  max
algorithm           
cbs         1.0    1
pp          1.0    1