"""Run the installed LeRobot trainer with the audited column-only query adapter."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from weldbot.fast_dataset import install
install()
from lerobot.scripts.lerobot_train import main

if __name__=='__main__':main()
