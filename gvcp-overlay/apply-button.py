from pathlib import Path
import sys
p=Path(sys.argv[1])/'Rover/GCS_Mavlink.cpp'
s=p.read_text()
key='    case MAV_CMD_DO_MOTOR_TEST:\n'
if s.count(key)!=1 or 'gvcp.button_preview' in s:
    raise SystemExit('Unexpected Rover motor test handler')
p.write_text(s.replace(key,key+(Path(__file__).parent/'Rover/button.inc').read_text()))
