# SOL_Code-RevA

Solderstation Rev A Code repository

# ToolChangeDetection
Requires hardware fix in order to woork. AIN0 (PD6) which is 
IRON_DEC_PIN can be simultaniously used as an analog comparator with 
AIN1 (PD7). The Iron Stand for standby must be connected to the 
IRON_DEC_PIN by an resistor so that the voltage when connected will be 
above the threshold voltage Vth, ideally around 1V. 
AIN1 must be tied to the threshold voltage (Vth, ideally around 1V) 
which can 
be done by a simple resistive divider. It should be lower than 0.2V * 
VDD to assure an acceptable low level for the standby signal.

The Hardware fix will lead to Vth+x on AIN0 (equal to a logic zero in 
the 
software) and therefore normal standby operation.
When the soldering iron however touches the tool change metal, the 
analog comperator interrupt will be triggered, locking the soldering 
station in off mode until a delay of TOOL_CHANGE_LOCK_DELAY (default 50) 
/ 100 * 1s has been waited for. This will allow bad contact to not cause 
issues while changing the tool.
Additionally the targert temperature will be set to 0°C. The user must 
therefore turn the soldering iron back on manually after the tool change 
occured as an additionally safety measure.

