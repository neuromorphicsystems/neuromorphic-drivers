def install_winusb_drivers():
    import argparse
    import sys

    parser = argparse.ArgumentParser(
        prog="neuromorphic-drivers-install-winusb-drivers",
        description="Install WinUSB drivers for Neuromorphic devices",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument(
        "--skip-system-warn",
        "-w",
        action="store_true",
        help="Do not print a warning on system check failure",
    )
    args = parser.parse_args()
    if sys.platform != "win32":
        if args.skip_system_warn:
            sys.exit(0)
        sys.stderr.write("WinUSB drivers are only compatible with Windows\n")
        sys.exit(1)
    from .neuromorphic_drivers import (  # ty: ignore[unresolved-import]
        install_winusb_drivers as extension_install_winusb_drivers,
    )

    if extension_install_winusb_drivers(
        sys.executable,
        '-c "import neuromorphic_drivers.neuromorphic_drivers as extension; extension.install_winusb_drivers()"',
    ):
        sys.stdout.write("installed WinUSB drivers\n")
    else:
        sys.stdout.write("WinUSB drivers are already installed\n")
