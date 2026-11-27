# Acil durdurma. Global: /fleet/estop (Dispatcher), yerel: /amr_X/estop_state.

std_msgs/Header header
bool engaged                    # true = dur ve kilitle, false = serbest bırak
string source                   # "dispatcher", "amr_1/stm32", "operator"...
string reason
