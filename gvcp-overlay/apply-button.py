from pathlib import Path
import sys
p=Path(sys.argv[1])/'Rover/GCS_Mavlink.cpp'
s=p.read_text()
key='    case MAV_CMD_DO_MOTOR_TEST:\n'
if s.count(key)!=1 or 'gvcp.button_preview' in s:
    raise SystemExit('Unexpected Rover motor test handler')
p.write_text(s.replace(key,key+(Path(__file__).parent/'Rover/button.inc').read_text()))

# Apply only to the pinned Rover version. Leave other vehicle types locked.
def replace_once(path, old, new):
    source = Path(sys.argv[1])/path
    text = source.read_text()
    if text.count(old)!=1:
        raise SystemExit('Unexpected arming code in '+path)
    source.write_text(text.replace(old,new))

replace_once('Rover/AP_Arming.cpp', '''    if (rover.g2.gvcp.enabled()) {
        check_failed(report, "GVCP bench: drive locked");''', '''    if (rover.g2.gvcp.enabled() && rover.g2.gvcp.blocks() != 0) {
        check_failed(report, "GVCP: %s", rover.g2.gvcp.block_reason());''')
replace_once('Rover/AP_Arming.cpp', '''    if (rover.g2.gvcp.enabled()) {
        return false;
    }''', '''    if (rover.g2.gvcp.enabled() &&
        (!do_arming_checks || checks_to_perform == 0 || method != AP_Arming::Method::MOTORTEST ||
         rover.g2.gvcp.blocks() != 0)) {
        return false;
    }''')
