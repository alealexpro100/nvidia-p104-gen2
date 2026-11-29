/*
 * p104gen2 - PCIe Gen2 unlock for NVIDIA P104 (and friends), userspace.
 *
 * Replaces the DKMS module patch: two volatile PL register writes over BAR0
 * make the link climb to Gen2 by itself (the LCTRL2 target write triggers
 * the speed change - no TLS edit, no explicit retrain), and a poll loop
 * re-asserts them if anything retrains the link down (the watchdog).
 *
 * Registers (BAR0, GP100 PMU/XPL window):
 *   0x8C040 LINK_CONFIG_0  MAX_LINK_SPEED [19:18]: 0=8GT 1=5GT 2=2.5GT
 *                          MAX_LINK_WIDTH [31:27]: lane count, keep != 0
 *   0x8C1C0 LINK_CTRL_2    target speed  [19:16]: 1=Gen2
 *   0x8872C FUSE_OVERRIDE  low 2 bits = 2 pins the Gen2 declaration
 *
 * Safety: never let LC0 width [31:27] become 0 (card drops off the bus),
 * never write 0x88004 (resets XVE). All writes are volatile: a cold reset
 * or FLR reverts them, the watchdog puts them back within one interval.
 *
 * Usage:
 *   p104gen2 --status [--bdf BDF[,BDF]]
 *   p104gen2 --once   [--bdf ...]
 *   p104gen2 --daemon [--interval N] [--bdf ...]
 *   p104gen2 --width N [--bdf ...]   (experimental width change, 1/2/4/8/16)
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dirent.h>
#include <syslog.h>
#include <time.h>
#include <unistd.h>
#include <sys/mman.h>

#define BAR0_SIZE 0x400000u
#define REG_LC0    0x8C040u
#define REG_LCTRL2 0x8C1C0u
#define REG_PRESENT 0x8C080u
#define REG_FUSEOV 0x8872Cu
#define PCI_SPEED(lcsta) ((lcsta) & 0xF)
#define PCI_WIDTH(lcsta) (((lcsta) >> 4) & 0x3F)

struct card {
	char bdf[32];
	char rp[32];    /* parent bridge (root port) bdf, empty if unknown */
	int cfg;      /* sysfs config fd */
	void *bar0;   /* mmap */
};

static uint32_t rd(void *bar, unsigned off)
{
	return *(volatile uint32_t *)((char *)bar + off);
}

static void wr(void *bar, unsigned off, uint32_t val)
{
	*(volatile uint32_t *)((char *)bar + off) = val;
}

/* walk PCIe extended capability list, return offset of cap id or 0 */
static unsigned find_cap(int cfg, uint8_t id)
{
	uint8_t off = 0x40, idb = 0; /* config space 0:512 via pread */
	for (int i = 0; i < 48 && off >= 0x40 && off < 0xFF; i++) {
		uint16_t hdr = 0;
		if (pread(cfg, &hdr, 2, off) != 2)
			return 0;
		idb = hdr & 0xFF;
		if (idb == id)
			return off;
		off = (hdr >> 8) & 0xFC;
		if (off == 0 && idb != 0) /* legacy chain through 0x34 */
			break;
	}
	/* legacy capabilities list at 0x34 (PCIe cap usually lives here) */
	uint8_t p = 0;
	if (pread(cfg, &p, 1, 0x34) != 1)
		return 0;
	for (int i = 0; i < 48 && p >= 0x40 && p < 0xFF; i++) {
		uint8_t idc = 0, next = 0;
		if (pread(cfg, &idc, 1, p) != 1)
			return 0;
		if (idc == id)
			return p;
		if (pread(cfg, &next, 1, p + 1) != 1)
			return 0;
		p = next & 0xFC;
	}
	return 0;
}

static int read_lnk(int cfg, unsigned cap, int *speed, int *width, int *lcap_speed, int *lcap_width)
{
	uint16_t lnksta = 0;
	uint32_t lcap = 0;
	if (!cap)
		return -1;
	if (pread(cfg, &lnksta, 2, cap + 0x12) != 2)
		return -1;
	if (pread(cfg, &lcap, 4, cap + 0x0c) != 4)
		return -1;
	*speed = PCI_SPEED(lnksta);
	*width = PCI_WIDTH(lnksta);
	*lcap_speed = lcap & 0xF;
	*lcap_width = (lcap >> 4) & 0x3F;
	return 0;
}

static int open_card(const char *bdf, struct card *c)
{
	char path[128];
	c->rp[0] = '\0';
	snprintf(path, sizeof(path), "/sys/bus/pci/devices/%s/config", bdf);
	c->cfg = open(path, O_RDWR);
	if (c->cfg < 0)
		return -1;
	snprintf(path, sizeof(path), "/sys/bus/pci/devices/%s/resource0", bdf);
	int res = open(path, O_RDWR | O_SYNC);
	if (res < 0) {
		close(c->cfg);
		return -1;
	}
	c->bar0 = mmap(NULL, BAR0_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, res, 0);
	close(res);
	if (c->bar0 == MAP_FAILED) {
		close(c->cfg);
		return -1;
	}
	snprintf(c->bdf, sizeof(c->bdf), "%s", bdf);
	/* sanity: BAR0 must answer (0xFFFFFFFF = off the bus or not ours) */
	if (rd(c->bar0, REG_LC0) == 0xFFFFFFFF) {
		munmap(c->bar0, BAR0_SIZE);
		close(c->cfg);
		return -1;
	}
	/* parent bridge: /sys/.../devices/.../Parent/Device -> derive Parent bdf */
	{
		char link[160], resolved[256];
		snprintf(link, sizeof(link), "/sys/bus/pci/devices/%s", bdf);
		if (realpath(link, resolved)) {
			char *slash = strrchr(resolved, '/');
			if (slash) {
				*slash = '\0';
				char *parent = strrchr(resolved, '/');
				snprintf(c->rp, sizeof(c->rp), "%s", parent ? parent + 1 : "");
				if (strncmp(c->rp, "0000:", 5) && strncmp(c->rp, "000", 3))
					c->rp[0] = '\0'; /* not a PCI bdf (root bus dir) */
			}
		}
	}
	return 0;
}

/* returns 0 if link already at Gen2+, 1 if still low, 2 if an FLR was just
 * issued (state will settle next cycle); flr_budget: 1 = FLR not used yet */
static int apply_gen2(struct card *c, int verbose, int *flr_budget)
{
	uint32_t lc0 = rd(c->bar0, REG_LC0);
	uint32_t lctl = rd(c->bar0, REG_LCTRL2);
	unsigned cap = find_cap(c->cfg, 0x10);
	int sp = 0, wd = 0, ls = 0, lw = 0;
	read_lnk(c->cfg, cap, &sp, &wd, &ls, &lw);

	uint32_t nl = (lc0 & ~(3u << 18)) | (1u << 18);   /* MAX_LINK_SPEED = 5 GT/s */
	uint32_t nt = (lctl & ~(0xFu << 16)) | (2u << 16); /* LCTRL2 target = Gen2 */
	int regs_good = ((lc0 >> 18) & 3) == 1 && ((lctl >> 16) & 0xF) == 2;

	if (regs_good && (sp >= 2 || !cap))
		return 0;

	wr(c->bar0, REG_FUSEOV, 0x6);             /* fused Gen2 declaration */
	wr(c->bar0, REG_LC0, nl);                 /* width bits preserved */
	wr(c->bar0, REG_LCTRL2, nt);              /* this write triggers the change */

	if (sp < 2 && cap) {
		uint16_t tls = 2, lnkctl = 0;
		uint32_t lcap32 = 0;
		pread(c->cfg, &lcap32, 4, cap + 0x0c);
		if ((lcap32 & 0xF) < 2 && *flr_budget > 0) {
			/* LCAP is a latch: FUSE_OVERRIDE only lands into it on a
			 * function reset. One FLR per budget, then retry.
			 * Never FLR under live mdev children - it wedges vfio. */
			char mp[96];
			snprintf(mp, sizeof(mp), "/sys/bus/pci/devices/%s/mdev_devices", c->bdf);
			DIR *md = opendir(mp);
			int mdevs = 0;
			if (md) {
				struct dirent *de;
				while ((de = readdir(md)))
					if (de->d_name[0] != '.')
						mdevs++;
				closedir(md);
			}
			if (mdevs) {
				syslog(LOG_ERR, "%s: LCAP latched low but %d mdev(s) active, refusing FLR", c->bdf, mdevs);
			} else {
				/* FLR with the nvidia core module bound poisons the FB
				 * flush engine (Xid 158, only power-cycle clears it). */
				DIR *mod = opendir("/sys/module/nvidia");
				if (mod) {
					closedir(mod);
					syslog(LOG_ERR, "%s: LCAP latched low but nvidia module is bound, refusing FLR (run before module load at boot)", c->bdf);
				} else {
				*flr_budget = 0;
				char rp[64];
				snprintf(rp, sizeof(rp), "/sys/bus/pci/devices/%s/reset", c->bdf);
				int rfd = open(rp, O_WRONLY);
				if (rfd >= 0) {
					ssize_t ign = write(rfd, "1", 1);
					(void)ign;
					close(rfd);
					syslog(LOG_WARNING, "%s: LCAP latched low, FLR to re-latch from FUSE_OVERRIDE", c->bdf);
					return 2; /* re-evaluate next cycle */
				}
				}
			}
		}
		/* link sitting low: the upshift speed is min of both partners'
		 * Target Link Speed, so raise the root port's TLS too, then
		 * retrain from the RP side (canonical requestor). Safe while
		 * TLS <= LCAP on both ends. */
		pwrite(c->cfg, &tls, 2, cap + 0x30);
		int rfc = -1;
		unsigned rcap = 0;
		if (c->rp[0]) {
			char path[128];
			snprintf(path, sizeof(path), "/sys/bus/pci/devices/%s/config", c->rp);
			rfc = open(path, O_RDWR);
			if (rfc >= 0) {
				rcap = find_cap(rfc, 0x10);
				if (rcap) {
					uint16_t rtls = 0;
					pread(rfc, &rtls, 2, rcap + 0x30);
					if ((rtls & 0xF) < 2)
						pwrite(rfc, &tls, 2, rcap + 0x30);
				}
			}
		}
		if (rfc >= 0 && rcap) {
			/* retrain from the RP */
			if (pread(rfc, &lnkctl, 2, rcap + 0x10) == 2) {
				lnkctl |= 1u << 5;
				pwrite(rfc, &lnkctl, 2, rcap + 0x10);
			}
		} else if (pread(c->cfg, &lnkctl, 2, cap + 0x10) == 2) {
			lnkctl |= 1u << 5;
			pwrite(c->cfg, &lnkctl, 2, cap + 0x10);
		}
		if (rfc >= 0)
			close(rfc);
		usleep(300000);
	}
	read_lnk(c->cfg, cap, &sp, &wd, &ls, &lw);
	if (verbose)
		fprintf(stderr, "%s: LC0 %08x->%08x LCTRL2 %08x->%08x LNKSTA speed=%d width=x%d\n",
			c->bdf, lc0, nl, lctl, nt, sp, wd);
	syslog(LOG_INFO, "%s: PCIe Gen2 unlock applied, speed=%d width=x%d", c->bdf, sp, wd);
	return sp >= 2 ? 0 : 1;
}

/* one-shot: reopen everything per cycle so FLRs / BAR changes / module
 * reloads can never leave a half-dead fd or a stale mapping behind. */
static int cycle_card(const char *bdf, int *flr_budget, int verbose)
{
	struct card c;
	snprintf(c.bdf, sizeof(c.bdf), "%s", bdf);
	if (open_card(bdf, &c) != 0)
		return -1; /* off the bus or BAR not up yet; retry next pass */
	int rc = apply_gen2(&c, verbose, flr_budget);
	munmap(c.bar0, BAR0_SIZE);
	close(c.cfg);
	return rc;
}

static int set_width(struct card *c, int lanes)
{
	uint32_t lc0 = rd(c->bar0, REG_LC0);
	uint32_t nl = (lc0 & ~(0x1Fu << 27)) | ((uint32_t)lanes << 27);
	if (((nl >> 27) & 0x1F) == 0) {
		fprintf(stderr, "%s: bad width %d\n", c->bdf, lanes);
		return -1;
	}
	wr(c->bar0, REG_LC0, nl);
	/* explicit retrain (same-value PL writes do not pulse the directive) */
	unsigned cap = find_cap(c->cfg, 0x10);
	uint16_t lnkctl = 0;
	if (cap && pread(c->cfg, &lnkctl, 2, cap + 0x10) == 2) {
		lnkctl |= 1u << 5; /* Retrain Link */
		pwrite(c->cfg, &lnkctl, 2, cap + 0x10);
	}
	usleep(300000);
	int sp, wd, ls, lw;
	read_lnk(c->cfg, cap, &sp, &wd, &ls, &lw);
	printf("%s: declared width=%d -> LNKSTA speed=%d width=x%d (cap x%d)\n",
	       c->bdf, lanes, sp, wd, lw);
	syslog(LOG_WARNING, "%s: width experiment: declared=%d negotiated=x%d", c->bdf, lanes, wd);
	return 0;
}

static void status(struct card *c)
{
	unsigned cap = find_cap(c->cfg, 0x10);
	int sp = 0, wd = 0, ls = 0, lw = 0;
	read_lnk(c->cfg, cap, &sp, &wd, &ls, &lw);
	printf("%s: LNKSTA speed=%d width=x%d | LNKCAP speed=%d width=x%d | "
	       "LC0=%08x (width=%d speed=%d) LCTRL2=%08x (target=%d) "
	       "0x8C080=%08x FUSE_OV=%08x\n",
	       c->bdf, sp, wd, ls, lw,
	       rd(c->bar0, REG_LC0),
	       (int)((rd(c->bar0, REG_LC0) >> 27) & 0x1F),
	       (int)((rd(c->bar0, REG_LC0) >> 18) & 3),
	       rd(c->bar0, REG_LCTRL2),
	       (int)((rd(c->bar0, REG_LCTRL2) >> 16) & 0xF),
	       rd(c->bar0, REG_PRESENT),
	       rd(c->bar0, REG_FUSEOV));
}

static int discover(struct card *cards, int max, const char *bdflist)
{
	int n = 0;
	if (bdflist) {
		char *dup = strdup(bdflist), *tok;
		for (tok = strtok(dup, ","); tok && n < max; tok = strtok(NULL, ","))
			if (open_card(tok, &cards[n]) == 0)
				n++;
			else
				fprintf(stderr, "%s: cannot open\n", tok);
		free(dup);
		return n;
	}
	DIR *d = opendir("/sys/bus/pci/devices");
	if (!d)
		return 0;
	struct dirent *e;
	while ((e = readdir(d)) && n < max) {
		if (strlen(e->d_name) < 12)
			continue;
		char path[128], val[16] = "";
		unsigned vend = 0, dev = 0;
		snprintf(path, sizeof(path), "/sys/bus/pci/devices/%s/vendor", e->d_name);
		FILE *f = fopen(path, "r");
		if (!f)
			continue;
		if (fscanf(f, "%x", &vend) != 1) { fclose(f); continue; }
		fclose(f);
		snprintf(path, sizeof(path), "/sys/bus/pci/devices/%s/device", e->d_name);
		f = fopen(path, "r");
		if (!f)
			continue;
		if (fscanf(f, "%x", &dev) != 1) { fclose(f); continue; }
		fclose(f);
		(void)val;
		if (vend != 0x10de)
			continue;
		/* P104 mining SKUs (GP104): 1b87=P104-100, 1b89/1b8b=variants;
		 * GP100 1b00 included since the PL window is identical. */
		if (dev != 0x1b87 && dev != 0x1b89 && dev != 0x1b8b && dev != 0x1b00)
			continue;
		if (open_card(e->d_name, &cards[n]) == 0)
			n++;
	}
	closedir(d);
	return n;
}

int main(int argc, char **argv)
{
	int mode_status = 0, mode_daemon = 0, width = -1, interval = 5;
	const char *bdflist = NULL;

	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "--status"))
			mode_status = 1;
		else if (!strcmp(argv[i], "--once"))
			mode_daemon = 0;
		else if (!strcmp(argv[i], "--daemon"))
			mode_daemon = 1;
		else if (!strcmp(argv[i], "--interval") && i + 1 < argc)
			interval = atoi(argv[++i]);
		else if (!strcmp(argv[i], "--width") && i + 1 < argc)
			width = atoi(argv[++i]);
		else if (!strcmp(argv[i], "--bdf") && i + 1 < argc)
			bdflist = argv[++i];
		else {
			fprintf(stderr, "usage: p104gen2 [--status|--once|--daemon|--width N] [--interval N] [--bdf B[,B]]\n");
			return 2;
		}
	}

	struct card cards[8];
	int n = discover(cards, 8, bdflist);
	if (n == 0) {
		fprintf(stderr, "no P104/GP10x (10de:1b87/1b89/1b8b/1b00) devices with accessible BAR0\n");
		return 1;
	}

	if (width > 0) {
		int rc = 0;
		for (int i = 0; i < n; i++)
			rc |= set_width(&cards[i], width);
		return rc;
	}
	if (mode_status) {
		for (int i = 0; i < n; i++)
			status(&cards[i]);
		return 0;
	}

	openlog("p104gen2", LOG_PID, LOG_DAEMON);
	char bdfl[8][64];
	int budget[8];
	for (int i = 0; i < n; i++) {
		size_t bl = strnlen(cards[i].bdf, 16);
		memcpy(bdfl[i], cards[i].bdf, bl);
		bdfl[i][bl] = '\0';
		budget[i] = 1;
		munmap(cards[i].bar0, BAR0_SIZE);
		close(cards[i].cfg);
	}

	if (!mode_daemon) {
		int rc = 0;
		for (int pass = 0; pass < 10; pass++) {
			int pending = 0;
			for (int i = 0; i < n; i++)
				pending |= cycle_card(bdfl[i], &budget[i], 1) == 2;
			rc = pending; /* exit status = final state, not history */
			if (!pending)
				break;
			sleep(2); /* FLR issued; let the latch settle, then finish */
		}
		return rc;
	}

	for (;;) {
		for (int i = 0; i < n; i++)
			cycle_card(bdfl[i], &budget[i], 0);
		struct timespec ts = { .tv_sec = interval };
		nanosleep(&ts, NULL);
	}
	return 0;
}
