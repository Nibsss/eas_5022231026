# Status rintangan terdekat dari /scan (dipublish oleh safety_monitor)
uint8 SAFE=0
uint8 WARNING=1
uint8 DANGER=2

std_msgs/Header header   # stamp dan frame_id (base_scan)
float32 min_distance     # jarak rintangan terdekat [m] (360 derajat)
float32 min_angle        # sudut rintangan terdekat [rad], 0 = depan, + = kiri
float32 front_distance   # jarak terdekat pada sektor depan (+/- front_half_angle) [m]
uint8 level              # SAFE / WARNING / DANGER
