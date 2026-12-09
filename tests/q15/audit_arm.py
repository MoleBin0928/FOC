"""Audit the Keil ARM disassembly of the steady current-control kernels.

Usage: python audit_arm.py path/to/fromelf-disassembly.txt
Calibration and voltage-open-loop modes intentionally retain their float path.
"""
from pathlib import Path
import re
import sys

text = Path(sys.argv[1]).read_text(errors="replace")
parts = re.split(r"^    i\.([^\n]+)\n", text, flags=re.M)
sections = dict(zip(parts[1::2], parts[2::2]))
roots = [
    "Current_Close_Loop", "Calculate_Phase_Current_mA", "Encoder_Read",
    "Motor_ClearControl",
]
required = {
    "Calculate_Sin_Cos_Q15", "Clark_Transform_Q15", "Park_Transform_Q15",
    "PID_Control_Q15", "IPark_Transform_Q15", "Calculate_SVPWM_Q15",
}
seen = set()
pending = roots[:]
while pending:
    name = pending.pop()
    if name in seen:
        continue
    assert name in sections, f"Missing function: {name}"
    body = sections[name]
    assert not re.search(r"__aeabi_[fd]|__aeabi_[ui]2[fd]|__aeabi_l2[fd]|__aeabi_ul2[fd]", body), name
    seen.add(name)
    targets = re.findall(r"\b(?:BL\w*|B(?:\.W)?)\s+([A-Za-z_][A-Za-z0-9_.$]*)", body)
    for target in targets:
        if target in sections and target not in seen:
            pending.append(target)
assert required <= seen, f"Unvisited current-control kernels: {required - seen}"
print(f"PASS: {len(seen)} ARM functions reachable from current-control kernels have no software float calls.")
print(", ".join(sorted(seen)))
