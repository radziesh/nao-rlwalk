# -*- coding: utf-8 -*-
"""Consent to disabling the Fall Manager without the web page (run ON THE ROBOT, Python 2.7).

  python fall_manager.py status    # what the preference file currently says
  python fall_manager.py allow     # allow disabling (same as "I understand the risks" on the web page)
  python fall_manager.py deny      # withdraw the consent

NAOqi documentation (naoqi/motion/reflexes-fall-manager): the consent is the ALMotion preference
ENABLE_DEACTIVATION_OF_FALL_MANAGER in /home/nao/.config/naoqi/ALMotion.xml.
After allow/deny: nao restart. The consent alone disables nothing - the Fall Manager keeps working
until a program calls ALMotion.setFallManagerEnabled(False) (e.g. measure.py --no-fall-manager).
A copy ALMotion.xml.bak is saved before every change.
"""
import os
import re
import shutil
import sys

PATH = os.path.expanduser("~/.config/naoqi/ALMotion.xml")
KEY = "ENABLE_DEACTIVATION_OF_FALL_MANAGER"
LINE = ('  <Preference name="%s" description="If true the deactivation of Fall Manager and other critical '
        'safety reflexes is allowed" value="%s" type="bool" />')
HEAD = ('<?xml version="1.0" encoding="UTF-8" ?>\n'
        '<ModulePreference name="aldebaran-robotics.com@ALMotionConfig" '
        'xmlns="http://www.aldebaran-robotics.com/ns/ALPreference" schemaLocation="ModulePreference.xsd">\n')
PAT = re.compile(r'[ \t]*<Preference\s+name="%s"[^>]*/>' % KEY)


def current(text):
    m = PAT.search(text)
    if not m:
        return None
    v = re.search(r'value="([^"]*)"', m.group(0))
    return v.group(1) if v else None


def edit(text, value):
    """Returns the new file content with KEY = value (appends, changes or creates the file)."""
    line = LINE % (KEY, value)
    if not text.strip():
        return HEAD + line + "\n</ModulePreference>\n"
    if PAT.search(text):
        return PAT.sub(line, text, count=1)
    i = text.rfind("</ModulePreference>")
    if i < 0:
        raise ValueError("%s does not look like a NAOqi preference file - not changing it" % PATH)
    return text[:i] + line + "\n" + text[i:]


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd not in ("status", "allow", "deny"):
        print(__doc__)
        return
    text = open(PATH).read() if os.path.exists(PATH) else ""
    print("%s: %s = %s" % (PATH, KEY, current(text) or "(missing = not allowed)"))
    if cmd == "status":
        return
    new = edit(text, "true" if cmd == "allow" else "false")
    if os.path.exists(PATH):
        shutil.copy(PATH, PATH + ".bak")
    elif not os.path.isdir(os.path.dirname(PATH)):
        os.makedirs(os.path.dirname(PATH))
    open(PATH, "w").write(new)
    print("saved: %s = %s (backup: %s.bak). Now: nao restart" % (KEY, current(new), PATH))


if __name__ == "__main__":
    main()
