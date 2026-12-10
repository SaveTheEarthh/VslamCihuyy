# vslam_pl_top out-of-context (OOC) timing constraint.
# PROVISIONAL: board PL clock frequency is not decided (see docs/integration.md "Open parameters").
# No package pins are constrained here: OOC synthesis only needs the clock.
# 200 MHz provisional target:
create_clock -period 5.000 -name aclk [get_ports aclk]
# Stretch target (matcher RTL comments aim at 300 MHz) - swap in to test:
# create_clock -period 3.333 -name aclk [get_ports aclk]
