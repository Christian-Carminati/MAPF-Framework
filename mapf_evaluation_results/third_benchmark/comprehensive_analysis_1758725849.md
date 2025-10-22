# MAPF Algorithm Evaluation - Comprehensive Analysis
Generated: 2025-09-24 16:57:29
Analysis based on 15 mission records

## Dataset Overview
- Total missions analyzed: 15
- Algorithms tested: cbs, pp
- Scenarios: converted
- Robot counts: [12]
- Successful missions: 15/15 (100.0%)

## Planning Performance Analysis
### Planning Time Statistics (seconds)
           count    mean     std     min     max
algorithm                                       
cbs            7  0.1362  0.0201  0.1120  0.1662
pp             8  0.0454  0.0100  0.0332  0.0606

### Mission Duration Statistics (seconds)
Based on successful missions only:
           count    mean    std     min     max
algorithm                                      
cbs            7  249.92  17.60  222.54  278.57
pp             8  268.08  17.11  248.71  296.40

### Solution Quality Analysis
Makespan Efficiency (Actual/Planned ratio - lower is better):
Makespan Efficiency (Actual/Planned ratio):
            mean    std
algorithm              
cbs        6.248  0.440
pp         6.702  0.428
            mean    std
algorithm              
cbs        6.248  0.440
pp         6.702  0.428

## Robot Performance Analysis
Average robot metrics across successful missions:

### Planned Path Length
             mean  std
algorithm             
cbs        22.333  0.0
pp         23.167  0.0

### Velocity
            mean    std
algorithm              
cbs        0.358  0.018
pp         0.355  0.011

### Total Distance
             mean    std
algorithm               
cbs        56.125  5.553
pp         55.959  5.379

## System Resource Usage
### Memory and CPU Statistics
          cpu_usage_avg        cpu_usage_max       memory_usage_avg       memory_usage_max      
                   mean    std          mean   std             mean   std             mean   std
algorithm                                                                                       
cbs               74.64  12.26         94.31  6.79            84.69  0.48            84.75  0.47
pp                71.40  12.75         93.40  6.26            84.92  0.64            84.96  0.63

### Multi-Machine Distribution
           mean  max
algorithm           
cbs         1.0    1
pp          1.0    1