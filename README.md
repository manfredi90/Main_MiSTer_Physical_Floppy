# MiSTer Main – Physical Floppy Support

Use real floppy disks on your MiSTer. Plug in a USB floppy drive, or a
[Greaseweazle](https://github.com/keirf/greaseweazle), pop in a disk and the core reads it live, just like the real machine
would. No need to make disk images first.

> **Heads up: this project was made with the help of AI.** The code was
> written together with Claude, and tested on real hardware
> with real disks. It works for me and I think it's neat, but keep a backup of the disks you
> care about.

## Thanks

This project was inspired by the work of
[Anime0t4ku](https://github.com/Anime0t4ku) and his
[Main_MiSTer_Physical_Disc](https://github.com/Anime0t4ku/Main_MiSTer_Physical_Disc),
which lets the MiSTer play real CDs from a USB drive. Seeing real discs
spinning on a MiSTer made me want the same thing for floppies. Thank you!

## What works

| Core | USB floppy drive | Greaseweazle | Saving to the disk |
|---|---|---|---|
| ao486, z486 | ✔ | ✔ | ✔ |
| PCXT, PCXT-EGA, PCAT-286 | ✔ | ✔ | ✔ |
| Amiga (Minimig), "flux" mode | – | ✔ | – (read only) |
| Amiga (Minimig), "AmigaDOS" mode | – | ✔ | ✔ |
| MacPlus | – | ✔ | – (read only) |
| MacLC, MacSE30, MacIIcx | – | ✔ | – (read only) |
| Atari ST, "flux" mode | – | ✔ | – (read only) |
| Atari ST, sector mode | – | ✔ | ✔ |
| MSX | – | ✔ | ✔ |

- **PC cores**: 720K and 1.44MB disks (and 360K/1.2MB ones with a 5.25"
  drive on the Greaseweazle, not tested yet). The drive only reads what the PC
  asks for, like a real one, and whatever you save goes straight back to the
  disk.
- **Amiga**, two ways to use it:
  - **Flux mode** hands the raw disk to the core, so it works with any Amiga
    disk, *copy protected games included*. Read only.
  - **AmigaDOS mode** works with normal AmigaDOS disks (Workbench, most games
    and demos) and lets you save to them.
- **Mac**: 400K and 800K Mac disks. The MacLC, MacSE30 and MacIIcx also take
  720K and 1.44MB disks. Mac disks are read only on purpose: they are getting
  rare, and writing them with a PC drive doesn't work with every drive.
- **Atari ST**, two ways to use it, like the Amiga:
  - **Flux mode** hands the raw disk to the core, which reads it the way the
    ST's floppy controller would, so *copy protected games work too*. Read
    only.
  - **Sector mode** works with normal ST disks of 9, 10 or 11 sectors per
    track, single or double sided, including the ones with a few extra tracks
    (81 to 83 cylinders) that many games and menu disks use, and lets you
    save to them.
- **MSX**: 720K and single sided 360K disks (and the rarer 640K and 320K
  ones with 8 sectors per track), the formats the core reads. Like the PC cores, the drive only reads what the
  MSX asks for, and whatever you save goes back to the disk. Copy protected
  originals don't work: the core only reads plain disks for now.

Disk images keep working exactly as before: you only get the real drive when
you pick the special file described below.

On the Atari ST this Main also reads STX, SCP and IPF images, like the
official one. IPF images need `libcapsimg.so` in `/media/fat/linux/` (the same
file the Minimig core uses for IPF): without it they don't mount and the menu
stays on "no disk". STX and SCP don't need it.

## What you need

- A MiSTer, of course
- One of these:
  - a **USB floppy drive**, the common kind you find online (tested with a
    Sony USB-FDU). PC cores only: the Atari ST (it can't read the ST's 10
    and 11 sector disks) and the MSX need the Greaseweazle.
  - a **Greaseweazle** (tested with V4.1) with a normal 3.5" PC
    floppy drive. Works with every core in the table.
- For the Amiga **flux mode**: a Minimig core from October 10, 2026 or newer
  (for now that's an unstable build). AmigaDOS mode works with any Minimig.
- For the **MacPlus**: an unstable build from September 17, 2026 or newer. The
  MacLC, MacSE30 and MacIIcx releases from late September / October 2026 are
  fine.
- For the Atari ST **flux mode**: an AtariST core from November 10, 2026 or
  newer, the first one that reads copy protected disks (STX, SCP and IPF
  images). Until it comes out officially, use the one attached to the
  release. Sector mode works with any AtariST core.
- For the **MSX**: the new MSX core (MiSTer name `MSX`, folder `games/MSX`,
  the one that used to be called MSX1).

## Installation

1. Download `MiSTer_Physical-Floppy` from the [Releases](../../releases) page
   and copy it to the root of your SD card, next to the normal `MiSTer` file.
   Don't replace the normal one!
2. Tell the MiSTer to use it for the cores you want: add these lines at the
   end of your `MiSTer.ini` (and of any other ini you use, like
   `MiSTer_HDMI.ini`). Only add the cores you actually use.

   ```ini
   [ao486]
   main=MiSTer_Physical-Floppy

   [z486]
   main=MiSTer_Physical-Floppy

   [PCXT]
   main=MiSTer_Physical-Floppy

   [PCXT-EGA]
   main=MiSTer_Physical-Floppy

   [PCAT-286]
   main=MiSTer_Physical-Floppy

   [Minimig]
   main=MiSTer_Physical-Floppy

   [MacPlus]
   main=MiSTer_Physical-Floppy

   [MacLC]
   main=MiSTer_Physical-Floppy

   [MacSE30]
   main=MiSTer_Physical-Floppy

   [MacIIcx]
   main=MiSTer_Physical-Floppy

   [AtariST]
   main=MiSTer_Physical-Floppy

   [MSX]
   main=MiSTer_Physical-Floppy
   ```

   When you load one of these cores the MiSTer switches to this Main by
   itself, and goes back to the normal one for every other core.
   If a core's section already has settings, put the `main=` line right
   under the core's name: lines after a `[video=...]` line are only read in
   that video mode, so the core would start with the normal Main.
3. Plug in your drive and start the core.

## How to use it

The first time you start a supported core, a small empty file shows up in its
games folder. Picking that file in the OSD, where you'd normally pick a disk
image, means "use the real drive":

| Core | File to pick | Where in the OSD |
|---|---|---|
| ao486, z486, PCXT, PCXT-EGA, PCAT-286 | `_USB_FLOPPY_.img` | Floppy A: or B: (works with the Greaseweazle too) |
| Amiga, flux mode | `_GREASEWEAZLE_.adf` | DF0: (or another drive) |
| Amiga, AmigaDOS mode | `_GREASEWEAZLE_DOS_.adf` | DF0: (or another drive) |
| Mac | `_GREASEWEAZLE_.dsk` | the floppy drive |
| Atari ST, flux mode | `_GREASEWEAZLE_.scp` | Floppy A: or B: in the ST menu |
| Atari ST, sector mode | `_GREASEWEAZLE_.st` | Floppy A: or B: in the ST menu |
| MSX | `_GREASEWEAZLE_.dsk` | Mount Drive 1 (or 2) |

After that, use the drive just like on the real computer: swap disks whenever
you want and the core notices.

A few things worth knowing:

- **Mac disks are loaded all at once.** The Mac cores read the whole disk as
  soon as it goes in, so you wait about 20 seconds for a 400K disk and 40 for
  an 800K one before the Mac sees it (about a minute for 1.44MB). That's just
  how these cores work.
- **Eject Mac disks from the Mac first** (drag them to the trash, or
  Cmd+E), then take the disk out of the drive.
- **Wait for the drive to stop before taking a disk out**, especially right
  after saving something: changes reach the disk a moment after the computer
  saves them.
- **Atari ST, flux mode**: the disk shows up write-protected, so a game
  that wants to save to it will complain (use sector mode for that). Tracks
  are read as the ST asks for them, so loading is a bit slower than from an
  image. Some games want a 50 Hz (European) TOS, and older ones TOS 1.02 or
  1.04 with 512K or 1MB, exactly as on a real ST.
- **Atari ST, sector mode**: formatting a disk from the ST isn't supported.
- **MSX**: the Mount Drive items only show up on machines with a floppy
  drive (or with an FDC cartridge in slot 1). A blank floppy that was never
  formatted isn't seen by the MSX: format it first (on a PC as 720K, or with
  the Greaseweazle). Formatting an already formatted disk again from the MSX
  isn't tested yet.
- **Write protect your precious disks** (slide the little tab). Windows, for
  example, likes to write to a floppy even when you're only copying files
  from it.

## Atari ST: making disks from .st images

Want to put a `.st` image back on a real floppy? The Greaseweazle can do it on
a PC, but you have to tell it the disk's format, and a `.st` file doesn't say
what it is. Its size does:

| Size in bytes | Sectors per track | Sides | Cylinders | Greaseweazle format |
|---|---|---|---|---|
| 368,640 | 9 | 1 | 80 | `atarist.360` |
| 409,600 | 10 | 1 | 80 | `atarist.400` |
| 450,560 | 11 | 1 | 80 | `atarist.440` |
| 737,280 | 9 | 2 | 80 | `atarist.720` |
| 819,200 | 10 | 2 | 80 | `atarist.800` |
| 901,120 | 11 | 2 | 80 | `atarist.880` |

Anything else usually has a few extra cylinders: divide the size by 512, then
by the sectors per track and by the sides, and you get the cylinders (81 to
83). For example 764,928 bytes = 9 sectors, 2 sides, 83 cylinders. Those don't
have a ready-made format, so make one: a small text file, say `st83.cfg`,
with the settings of the matching standard format (from the Greaseweazle's
`diskdefs_atarist.cfg`) and your number of cylinders:

```
disk st83
    cyls = 83
    heads = 2
    tracks * ibm.mfm
        secs = 9
        bps = 512
        gap3 = 84
        rate = 250
        iam = no
    end
end
```

then write the disk with:

```
gw write --diskdefs st83.cfg --format st83 game.st
```

For 10 or 11 sectors, copy `gap3` and `rate` from `atarist.800` or
`atarist.880`: 11 sectors only fit on a track with tiny gaps and a slightly
faster write. Don't skip the extra cylinders: cracked games often keep part of
the game there, outside the files.

Two tips:

- **Use a clean floppy, or one you've formatted.** The Greaseweazle only
  writes the cylinders of the image: leftovers of an earlier, bigger format
  stay on the tracks after it.
- **Read it back** (`gw read` with the same format) and check that every
  sector is found. The extra cylinders are the first to go on a tired floppy.

## PCAT-286 users: give the BIOS a bit more patience

With a real drive, the PCAT-286 can show "drive not ready" or "error on drive
A" after the drive has been idle for a few seconds, for example right when you
launch a game after typing the command. The drive is fine: its motor has
stopped, and spinning it up again takes a little over a second, but the core's
Mr. BIOS only waits about one second for the floppy before giving up.

The fix is a tiny change to the BIOS, so it waits about 3 seconds instead.
Mr. BIOS is commercial software, so I can't share a patched copy, but the
[`tools/patch_mrbios_floppy.py`](tools/patch_mrbios_floppy.py) script makes one
from your own `MR_BIOS_1.65_286_64K.ROM`:

1. Copy the script next to your BIOS file (it needs Python 3) and run:

   ```
   python patch_mrbios_floppy.py MR_BIOS_1.65_286_64K.ROM
   ```

   It checks that the file is the right BIOS, then writes
   `MR_BIOS_1.65_286_64K_floppy3s.ROM` next to it. Your original file stays as
   it is.
2. Put the new file in `games/PCAT-286` on your SD card and select it as the
   BIOS in the PCAT-286 OSD.

Only the floppy wait changes; everything else in the BIOS is the same. The one
thing you'll notice is that "drive not ready" with an empty drive now takes
3 seconds to appear instead of 1.

## Optional settings

These go in the `[MiSTer]` section of your ini, or in a core's section:

| Setting | What it does |
|---|---|
| `PFLOPPY_DRIVE=0` | Use whatever drive is connected, Greaseweazle first (default) |
| `PFLOPPY_DRIVE=1` | USB floppy drive only |
| `PFLOPPY_DRIVE=2` | Greaseweazle only |
| `PFLOPPY_GW_DRIVE=0` | Find the drive on the Greaseweazle automatically (default) |
| `PFLOPPY_GW_DRIVE=1` or `2` | The drive is on the Greaseweazle's A or B connector |
| `PFLOPPY_GW_MOTOR_MS=500` | How long the Greaseweazle waits for the drive motor to spin up, in milliseconds (default: the Greaseweazle's own 750). Lower means the drive answers sooner after a pause; don't go so low that your drive misreads right after starting. |
| `PFLOPPY_PRELOAD=1` | PC cores: read the whole disk in the background as soon as it goes in. Can help when a program gives up because the drive is too slow. Off by default, so the drive only reads what's needed, like a real one. |
| `PFLOPPY_LOG=1` | Write a log of what the drive does to `logs/pfloppy.log` on the SD card (see below). Off by default. |

## Extras when you use it for the menu too

This Main also has a few small improvements that have nothing to do with
floppies. You get them when the menu itself runs on this Main: add this to
your ini files, together with the lines above.

```ini
[Menu]
main=MiSTer_Physical-Floppy
```

- **More than 4 ini files.** The root still holds `MiSTer.ini` plus up to 3
  `MiSTer_*.ini` (the first 3 in alphabetical order): those are the ones on
  the shortcuts and on the Select INI screen at boot. Put any other ini in an
  `INI` folder in the root of the SD card. The Config line in Misc. Options
  shows the ini in use: select it to open the list of all of them, root and
  `INI` folder, and pick one to load it.
- **Switch ini from the keyboard.** With the OSD open, hold Esc and press an
  arrow, like Back + dpad on a gamepad: right is `MiSTer.ini`, left/up/down
  are the 3 alternative ones.
- **Scripts in the core list.** In System → Scripts, press Select on the
  gamepad (or the key left of 1 on the keyboard) to add or remove the
  highlighted script: it then shows up in a Script section of the core list,
  so you can start it from there.

Every ini you switch to, the ones in `INI` included, needs the `[Menu]` lines
above. If one doesn't have them, the menu restarts with the normal Main and
these extras are gone (an ini past the 4th falls back to `MiSTer.ini`).

## Zaparoo users

Use [Zaparoo](https://zaparoo.org) 2.21.0 or newer: it leaves the
Greaseweazle alone. Older versions probe it as if it were an NFC reader and
the floppy stops working, so update Zaparoo if you have one of those.

## Known issues

- **Windows 95 on ao486/z486** can show floppy errors, or even a blue screen,
  while copying files from a floppy. It happens with disk images too, so it's
  a core thing, not a problem with the real drive.
- **Amiga flux mode**: a few demos with very tricky loaders don't start (for
  example *Desert Dream* by Kefrens). They work in AmigaDOS mode, or from an
  ADF.
- **Mac disks** are read only, and slow to load (see above).
- **Atari ST**: flux mode was tested with protected disks written from IPF
  images (Turrican II, Crack Down, North & South, Ghouls 'n Ghosts), not with
  original disks yet.
- **Not every PC drive reads Mac disks well.** Mac disks are recorded in a
  way PC drives weren't made for, and some drives struggle with the inner
  tracks (cylinders 48 to 79): the log then shows lots of bad sectors there,
  and the disk takes much longer to load. If that happens, try another drive:
  the same disk may read perfectly.

## If something goes wrong

**Disks that suddenly won't load?** Before anything else, check the power.
Floppy drives are hungry, and a weak power supply or a poor USB cable can
mess up the reading even when the drive seems to spin just fine (I lost a
morning to this, with games that worked the day before). Try a different
power supply or USB power cable, or connect the drive through a powered USB
hub. The typical signs: the head makes strange noises, disks load only some
of the time, and the heavier cores (ao486, z486) fail more often than the
others. If the log says "missed steps: check the drive's power supply", that's
it.

**Still errors with good power?** The drive itself may be worn out: an old
drive can start missing steps or misreading one side, and then die. If
several disks fail in the same place, try another drive.

For a closer look, turn on the log: add `PFLOPPY_LOG=1` to the `[MiSTer]`
section of your ini. Everything the drive does then ends up in
`logs/pfloppy.log` on your SD card: which drive was found, which disk went in,
read and write errors and so on, and the log of the previous core you ran is
kept as `logs/pfloppy_prev.log`. It's off by default so the SD card isn't
written for nothing. Please attach it if you open an issue.

## Building

Same as the normal Main, see the
[MiSTer compile guide](https://mister-devel.github.io/MkDocs_MiSTer/developer/mistercompile/#general-prerequisites-for-arm-cross-compiling).
All the floppy code lives in `support/physical_floppy`.

## Credits

- [Anime0t4ku](https://github.com/Anime0t4ku), for Main_MiSTer_Physical_Disc
  and the idea behind all this
- [Keir Fraser](https://github.com/keirf), for the Greaseweazle and its host
  tools (public domain): the flux decoding here follows their PLL, and the Mac
  disk code comes from them
- The Mac checksum code goes back to
  [FluxEngine](https://github.com/davidgiven/fluxengine) by David Given and to
  [MAME](https://www.mamedev.org)
- Sorgelig and all the MiSTer developers, for the MiSTer and its Main
- The authors of the cores this works with

Based on [Main_MiSTer](https://github.com/MiSTer-devel/Main_MiSTer) and, like
it, licensed under the GPL v3.
