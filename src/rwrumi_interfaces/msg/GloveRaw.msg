# One sweep of the glove sensor hub (XIAO SAMD21, firmware/xiao_sensor_hub_multi_select).
# Raw 12-bit ADC readings (0..4095) exactly as the XIAO sent them, so a later calibration can
# be applied to recordings.

std_msgs/Header header        # stamp = host time the line arrived

uint32 seq                    # sweep counter from the XIAO (gaps = dropped lines)
uint32 mcu_time_us            # XIAO micros() at the start of the sweep (wraps after ~71 min)

string[] rotary_names         # joint read on each mux channel, in channel order (C0..C15)
uint16[] rotary               # rotary sensor readings, same order

string[] force_names          # finger of each force sensor (A1..A5)
uint16[] force                # force sensor readings, higher = more force
