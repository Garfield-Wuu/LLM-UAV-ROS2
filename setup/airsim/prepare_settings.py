"""Create a separate AirSim settings file for PX4 SITL on WSL 2 (NAT mode)."""

import argparse
import ipaddress
import json
from pathlib import Path


def private_ipv4(value):
    address = ipaddress.IPv4Address(value)
    private_ranges = ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")
    if not any(address in ipaddress.IPv4Network(cidr) for cidr in private_ranges):
        raise argparse.ArgumentTypeError("expected a private Windows IPv4 address")
    return str(address)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host", type=private_ipv4, help="Windows-side WSL NAT address")
    parser.add_argument("output", type=Path, help="new file to create")
    args = parser.parse_args()

    template = Path(__file__).resolve().with_name("px4-wsl2.template.json")
    settings = json.loads(template.read_text(encoding="utf-8"))
    settings["Vehicles"]["PX4"]["LocalHostIp"] = args.host
    try:
        with args.output.open("x", encoding="utf-8") as output:
            json.dump(settings, output, indent=2)
            output.write("\n")
    except FileExistsError:
        parser.error("output already exists, choose another file")
    except OSError as error:
        parser.error(str(error))
    print("Created", args.output)


if __name__ == "__main__":
    main()
