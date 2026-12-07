# AutoCart robot status (CONTRACT 2.5), published by the bridge on /autocart/status at 10 Hz + on change.
uint8 MODE_BOOT=0
uint8 MODE_DISARMED=1
uint8 MODE_HOMING=2
uint8 MODE_ARMED=3
uint8 MODE_ESTOP=4
uint8 MODE_FAULT=5
uint8 MODE_LINK_LOST=255        # set by the bridge, not the ESP
uint8 DRIVE_NONE=0
uint8 DRIVE_NAV=1
uint8 DRIVE_TELEOP=2
builtin_interfaces/Time stamp
uint8 mode
uint8 drive_source              # mux state (2.3)
bool estop
bool link_ok                    # STATE received within 200 ms
bool heartbeat_ok
bool config_ok                  # firmware has the full CONFIG set
bool cliff_override             # override active in firmware
uint16 fault_bits
string[] active_faults          # names from contract 1.5
string[] homed_joints
string[] moving_joints
float32 battery_voltage         # V, 5 s mean (elec rev C9: 0 = not measured, the ESP32 has no battery sense)
float32 cliff_range             # m, NaN if invalid
bool imu_ok
bool tof_ok
string firmware                 # "1.1 a1b2c3d4"
uint8 reset_reason
uint32 rx_crc_errors_esp
uint32 rx_crc_errors_host
uint32 rx_seq_gaps_host
float32 link_rtt_ms             # from cmd_seq echo, 1 s mean
string last_refusal             # why the last ARM was refused / why the link is unusable ("" = none)
