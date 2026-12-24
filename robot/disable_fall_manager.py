# -*- coding: utf-8 -*-
"""Switches the NAOqi Fall Manager off for RLWalk (run ON THE ROBOT, Python 2.7).

  python disable_fall_manager.py            # Fall Manager off while the policy runs
  python disable_fall_manager.py --enable   # back to the default: Fall Manager on

Why: the Fall Manager releases the motors as soon as the centre of mass leaves the feet. That also happens while the policy
is catching a push with a step, so it often ends recoveries that the policy would have finished. RLWalk has its own fall
detection (all motors limp in the same 10 ms cycle when a fall is certain), which is tuned not to cut off a recovery.

Two steps, both done by this script:
  1. the consent ENABLE_DEACTIVATION_OF_FALL_MANAGER in ~/.config/naoqi/ALMotion.xml (the same as "I understand the risks"
     on the robot's web page; see fall_manager.py). NAOqi reads it only at start: after the first run, `nao restart`
     and run this script once more.
  2. RLWalk.setFallManager false: from the next RLWalk.start the Fall Manager is off while the policy runs and on again
     when it ends. The module forgets this when NAOqi restarts, so run the script after every `nao restart`
     (or put it in a start-up script).
"""
from __future__ import print_function
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fall_manager as F


def qicli(*args):
    p = subprocess.Popen(["qicli", "call"] + list(args), stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    out = p.communicate()[0].decode("utf-8", "replace").strip()
    return p.returncode, out


def main():
    enable = "--enable" in sys.argv
    if enable:
        code, out = qicli("RLWalk.setFallManager", "true")
        print(out)
        sys.exit(code)
    text = open(F.PATH).read() if os.path.exists(F.PATH) else ""
    if F.current(text) != "true":
        new = F.edit(text, "true")
        if not os.path.isdir(os.path.dirname(F.PATH)):
            os.makedirs(os.path.dirname(F.PATH))
        if text:
            open(F.PATH + ".bak", "w").write(text)
        open(F.PATH, "w").write(new)
        print("Consent saved in %s." % F.PATH)
        print("NAOqi reads it only at start: run `nao restart`, wait until the robot has booted, then run this script again.")
        return
    code, out = qicli("RLWalk.setFallManager", "false")
    print(out)
    if code != 0:
        print("RLWalk did not answer - is librlwalk.so in the [user] section of autoload.ini and NAOqi running?")
        sys.exit(code)
    print("Fall Manager: off while the policy runs (from the next RLWalk.start). Run this again after every `nao restart`.")


if __name__ == "__main__":
    main()
