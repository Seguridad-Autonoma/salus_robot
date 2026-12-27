"""ROS launch prefix for the historical Polo clock-only experiment."""

from pathlib import Path
import sys

from salus_navigation.polo_clock import PoloClockServer, spin_simulation


def main():
    if len(sys.argv) < 2 or Path(sys.argv[1]).name != "nav_command_server":
        raise SystemExit("Expected the simulation nav_command_server executable")
    spin_simulation(PoloClockServer, sys.argv[1:])


if __name__ == "__main__":
    main()
