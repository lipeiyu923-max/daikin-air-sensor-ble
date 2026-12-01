import sys


OFFLINE_COMMANDS = {"elf2image", "image-info", "merge-bin", "version"}
SERIAL_OPTIONS = {"--port", "-p", "--baud", "-b", "--before", "--after"}


def offline_args(args):
    args = list(args)
    if args and args[0] == "esptool":
        args.pop(0)
    if any(arg.startswith("@") for arg in args):
        raise ValueError("response files are disabled in the protected build wrapper")
    if any(arg.split("=", 1)[0] in SERIAL_OPTIONS for arg in args):
        raise ValueError("serial options are disabled in the protected build wrapper")
    commands = [arg for arg in args if arg in OFFLINE_COMMANDS]
    if len(commands) != 1:
        raise ValueError("only offline image-generation commands are permitted")
    for command in ("write-flash", "write_flash", "erase-flash", "erase_flash",
                    "erase-region", "erase_region", "read-flash", "read_flash",
                    "run", "load-ram", "load_ram"):
        if command in args:
            raise ValueError("device access is disabled in the protected build wrapper")
    return args


def main():
    try:
        args = offline_args(sys.argv[1:])
    except ValueError as error:
        print(f"BLOCKED: {error}. Use the separately verified guarded OTA tool; "
              "ordinary flash/app-flash would overwrite factory regions.", file=sys.stderr)
        return 2
    import esptool
    esptool.main(args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
