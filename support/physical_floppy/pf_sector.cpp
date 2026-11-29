/*
 * Physical floppy for the sector image cores: the drive in one of the floppy
 * drives of a core that reads plain sector images (the sectors of the disk
 * in order, cylinder by cylinder, side 0 then side 1) through the generic
 * image slots.
 *
 * The core asks for the sectors as it emulates its floppy controller: the
 * order is the one of the sector engine (physical_floppy.cpp), a sector not
 * read yet is answered later (the core waits). The core takes the geometry
 * from the image size.
 *
 * A disk inserted, removed or changed is mounted again, as when another
 * image is picked in the OSD. Writes go to the sector engine, which writes
 * them to the disk in the background (as for the PC cores); a disk with its
 * write-protect tab set is shown write-protected.
 *
 * The cores:
 * - Atari ST (floppy A:/B:, slots 0 and 1), the Greaseweazle drive: 9 to 12
 *   sectors per track, 79 to 85 cylinders, one or two sides, HD from 1 MB
 *   (rtl/fdc1772 of the core). A disk inserted is mounted again through
 *   tos_insert_disk: the ST notices the change through the write-protect
 *   line. Formatting from the ST does not work (the core ends the track
 *   writes of a sector image at once, without data): format the floppies on
 *   a PC.
 * - MSX (Mount Drive 1/2, slots 1 and 2), the Greaseweazle drive: 720K, 640K, 360K or 320K (8 or 9 sectors per track, 80
 *   cylinders, one or two sides), the sizes rtl/peripheral/FDD/fdd.sv takes.
 *   The core reads a whole track per request and sees the disk change with
 *   the new mount.
 */

#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "physical_floppy.h"
#include "pf_drive.h"
#include "../../user_io.h"
#include "../../spi.h"
#include "../st/st_tos.h"
#include "../st/st_fdd.h"
#include "../msx/msx.h"

typedef struct
{
	const char *name;                       // for the log
	const char *placeholder;
	int format;                             // pfloppy_set_format
	int first_slot, last_slot;              // image slots of the floppy drives
	void (*log_attach)(int unit);           // unit 0 = first drive
	int (*geometry_ok)(const pfloppy_media_t *m);
	void (*remount)(int index, const char *path);
} sector_core_t;

static void st_log_attach(int unit)
{
	pf_log("Atari ST floppy %c: Atari ST and PC disks (9 to 11 sectors per track)", 'A' + unit);
}

static int st_geometry_ok(const pfloppy_media_t *m)
{
	int sps = m->heads == 2 ? m->total_sectors / 2 : m->total_sectors;
	if (m->spt > 12) sps /= 2;
	return (m->heads == 2 ? m->total_sectors > 85 * 12 : m->total_sectors <= 85 * 12) && sps >= 79 * 9 && sps <= 85 * 12;
}

static void st_remount(int index, const char *path)
{
	tos_insert_disk(index, path);
}

static void msx_log_attach(int unit)
{
	pf_log("MSX drive %d: MSX disks (720K, 640K, 360K, 320K)", unit + 1);
}

static int msx_geometry_ok(const pfloppy_media_t *m)
{
	return m->cylinders == 80 && (m->heads == 1 || m->heads == 2) && (m->spt == 8 || m->spt == 9);
}

static void msx_remount(int index, const char *path)
{
	user_io_file_mount(path, index);
}

static const sector_core_t st_core  = { "ST",  PFLOPPY_ST_PLACEHOLDER,  PFLOPPY_FORMAT_ST, 0, 1, st_log_attach,  st_geometry_ok,  st_remount };
static const sector_core_t msx_core = { "MSX", PFLOPPY_MSX_PLACEHOLDER, PFLOPPY_FORMAT_MSX, 1, 2, msx_log_attach, msx_geometry_ok, msx_remount };

static const sector_core_t *core(void)
{
	if (is_st()) return &st_core;
	if (is_msx()) return &msx_core;
	return NULL;
}

static int sc_slot = -1;            // slot with the placeholder, -1 none
static char sc_path[1024];
static int sc_sectors = 0;          // image sectors, 0 = no disk
static int sc_placeholder_done = 0;
static int sc_write_logged = 0;
static int sc_wp = 1;               // disk write-protected (or none)

int pfloppy_sector_core(void)
{
	return core() != NULL;
}

int pfloppy_is_sector_placeholder(int index, const char *path)
{
	const sector_core_t *c = core();
	if (!c || index < c->first_slot || index > c->last_slot || !path || !path[0]) return 0;
	const char *p = strrchr(path, '/');
	p = p ? p + 1 : path;
	return !strcasecmp(p, c->placeholder);
}

int pfloppy_sector_slot(void)
{
	return sc_slot;
}

uint64_t pfloppy_sector_mount(int index, const char *path)
{
	const sector_core_t *c = core();
	if (!c) return 0;

	if (pfloppy_st_flux_slot() >= 0) pfloppy_st_flux_unmount(pfloppy_st_flux_slot());  // the ST flux mode had the drive
	if (sc_slot >= 0 && sc_slot != index) pfloppy_sector_unmount(sc_slot);
	snprintf(sc_path, sizeof(sc_path), "%s", path);

	if (sc_slot != index)
	{
		pfloppy_set_format(c->format);
		// not waiting for the drive: the slot is empty until the disk is found
		// (pfloppy_sector_poll mounts it then)
		pfloppy_attach_async(index - c->first_slot);
		sc_slot = index;
		sc_sectors = 0;
		sc_write_logged = 0;
		sc_wp = 1;
		c->log_attach(index - c->first_slot);
		return 0;
	}
	pfloppy_media_event();

	pfloppy_media_t m;
	pfloppy_get_media(&m);
	if (!m.present)
	{
		sc_sectors = 0;
		sc_wp = 1;
		return 0;
	}
	sc_wp = m.write_protected;
	sc_sectors = m.total_sectors;

	pf_log("disk given to the core: %dK, %d sectors/track, %d side(s), %d cylinders, %s%s", sc_sectors / 2, m.spt, m.heads, m.cylinders,
		sc_wp ? "write-protected" : "writable", c->geometry_ok(&m) ? "" : " (a geometry the core may not take)");
	return (uint64_t)sc_sectors * 512;
}

int pfloppy_sector_write_protected(void)
{
	return sc_slot < 0 || sc_wp;
}

void pfloppy_sector_unmount(int index)
{
	if (index != sc_slot) return;
	pfloppy_detach();
	sc_slot = -1;
	sc_sectors = 0;
}

int pfloppy_sector_sd_service(int disk, fileTYPE *, int op, uint64_t lba64, int sz, int ack)
{
	uint32_t lba = (uint32_t)lba64;
	if (sc_slot < 0 || disk != sc_slot || !op) return 0;

	static uint8_t buf[64 * 512];
	if (sz > (int)sizeof(buf)) sz = sizeof(buf);
	int n = sz / 512;

	if (op & 1)
	{
		for (int k = 0; k < n; k++)
		{
			uint32_t s = lba + k;
			if ((int)s >= sc_sectors)
			{
				memset(buf + k * 512, 0, 512);
				continue;
			}
			int r = pfloppy_read(s, buf + k * 512);
			if (!r) return -1;                       // not read yet: the core waits
			if (r < 0) memset(buf + k * 512, 0, 512); // unreadable
		}
		EnableIO();
		spi_w(UIO_SECTOR_RD | ack);
		spi_block_write(buf, user_io_get_width(), sz);
		DisableIO();
		return 1;
	}

	// a write: to the sector engine, which writes it to the disk in the background
	EnableIO();
	spi_w(UIO_SECTOR_WR | ack);
	spi_block_read(buf, user_io_get_width(), sz);
	DisableIO();
	if (lba + n > (uint32_t)sc_sectors || pfloppy_write(lba, buf, n) < 0)
	{
		// write-protected, no disk or past its end: the data is lost
		if (!sc_write_logged)
		{
			const sector_core_t *c = core();
			sc_write_logged = 1;
			pf_log("the %s wrote sector %u: not written (%s)", c ? c->name : "core", lba, sc_wp ? "write-protected disk" : "no disk or outside it");
		}
	}
	return 1;
}

void pfloppy_sector_poll(void)
{
	const sector_core_t *c = core();
	if (!c) return;

	if (!sc_placeholder_done)
	{
		sc_placeholder_done = 1;
		pfloppy_create_placeholder_named(HomeDir(), c->placeholder);
	}
	if (sc_slot < 0) return;
	if (pfloppy_media_event())
	{
		// mount again: the core sees the new size (and the ST the write-protect change)
		char path[1024];
		snprintf(path, sizeof(path), "%s", sc_path);
		c->remount(sc_slot, path);
	}
}
