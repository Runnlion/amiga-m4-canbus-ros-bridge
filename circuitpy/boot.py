# Copy this to the root of the CIRCUITPY drive to enable the data serial port.
# After copying, power cycle the M4 for it to take effect.
# The M4 will then expose TWO serial ports:
#   - console: REPL + debug prints + WASD control
#   - data:    binary protocol for programmatic control
import usb_cdc

usb_cdc.enable(console=True, data=True)
