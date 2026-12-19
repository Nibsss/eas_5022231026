# Status misi patroli (dipublish oleh mission_manager)
std_msgs/Header header
string state             # IDLE / RUNNING / RETURNING_HOME / FINISHED / STOPPED
int32 current_index      # indeks titik yang sedang dituju (0-based, -1 bila tidak ada)
int32 total_points       # jumlah titik patroli (tanpa titik awal)
string current_name      # nama titik/ruangan yang sedang dituju
geometry_msgs/Pose2D current_goal
string[] point_names     # daftar nama titik
string[] point_results   # PENDING / REACHED / FAILED untuk tiap titik
