# `fs` — filesystem layout

Everything that persists on the robot lives in LittleFS, mounted at `/lfs` from the
`storage` partition of `partitions.csv`.

| Path | Content |
|---|---|
| `/lfs/0` … `/lfs/F` | one directory per selector slot |
| `/lfs/<X>/init.lua` | boot script of that slot (loaded when the selector is on `X`) |
| `/lfs/<name>` | shared modules (`require("name")`), uploaded with slot `-1` |

Slots are numbered in **hexadecimal**, matching the selector label (`0`-`F`).

## Files

| File | Role |
|---|---|
| `storage.c/h` | `storage_init()`: mounts (and formats on failure) the LittleFS partition |
| `slots.c/h` | single source of truth for the slot paths (`slot_directory()`, `slot_boot_script()`) |

Both the upload handler in `commands/commands.c` and the Lua VM boot path use
`slots.h`, so the two can never disagree about where a slot lives.

## Notes

- `storage_init()` runs first in `app_main()`, before the VM or the network: the VM
  loads its boot script at start and the upload handler needs the VFS mounted.
- `format_if_mount_failed` is enabled on purpose: a fresh board with an unformatted
  partition must still boot and accept its first upload.
- The slot directories are created by `handle_file_transfer()` on upload, not at boot.
