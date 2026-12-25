// SPDX-License-Identifier: MIT
// wuji's apfs_boot_util: UniXNU's scripts/macos-boot-shims/apfs_boot_util.c (nothing to mount, every phase succeeds), and in phase 2 the
// files a new macOS has on its Data volume.
//
// The Data seed that is handed out holds directories and links only, none of Apple's files (scripts/wuji-skeleton-seed.py), and MARK. Phase 2
// is where macOS mounts its own Data volume, so nothing has used it yet: opendirectoryd, usermanagerd and loginwindow start later. While
// MARK is there nobody ever has, and the whole work is done again from the start, whatever an earlier boot got to. Without MARK, which is
// every volume that is in use, nothing here writes a file.
#include <errno.h>
#include <fcntl.h>
#include <fts.h>
#include <copyfile.h>
#include <limits.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/reboot.h>
#include <sys/stat.h>
#include <sys/xattr.h>
#include <time.h>
#include <unistd.h>

#ifndef ROOT            // the host test has a tree of its own, and stops at any step
#define ROOT ""
#define step()
#define ROOTLESS "com.apple.rootless"
#endif
#define DATA ROOT "/System/Volumes/Data"
#define TEMPLATE ROOT "/System/Library/Templates/Data"
#define MARK DATA "/private/var/db/.wuji-skeleton"
#define say(...) fprintf(stderr, "wuji first boot: " __VA_ARGS__)

typedef bool visit(const char *from, const char *to);

// com.apple.rootless and SF_RESTRICTED are refused to everyone but Apple's installer, and rootless-init sets them later in the boot; the
// seeds made on a Mac are without them too. A compressed file is written out as a plain one.
#define NOT_SET (SF_RESTRICTED | UF_COMPRESSED)

static bool
attributes(int from, int to)
{
	char names[4096];
	ssize_t length = flistxattr(from, names, sizeof names, 0);
	bool ok = length >= 0;
	for (char *name = names; ok && name < names + length; name += strlen(name) + 1) {
		if (strcmp(name, ROOTLESS) == 0) {
			continue;
		}
		ssize_t size = fgetxattr(from, name, NULL, 0, 0, 0);
		void *value = size < 0 ? NULL : malloc((size_t)size + 1);
		ok = value != NULL && fgetxattr(from, name, value, (size_t)size, 0, 0) == size && fsetxattr(to, name, value, (size_t)size, 0, 0) == 0;
		free(value);
	}
	return ok;
}

// One file, complete under another name before it takes its own. The other name is always the same, so a boot that was cut short leaves
// nothing that the next one does not replace.
static bool
copy(const char *from, const char *to)
{
	char part[PATH_MAX];
	struct stat st;
	if (snprintf(part, sizeof part, "%s.wuji-tmp", to) >= (int)sizeof part) {
		errno = ENAMETOOLONG;
		part[0] = 0;
	}
	int in = part[0] ? open(from, O_RDONLY | O_NOFOLLOW) : -1, out = -1;
	step();
	bool ok = in >= 0 && fstat(in, &st) == 0 && (unlink(part) == 0 || errno == ENOENT) &&
	    (out = open(part, O_RDWR | O_CREAT | O_EXCL, 0600)) >= 0;
	step();
	ok = ok && fcopyfile(in, out, NULL, COPYFILE_DATA | COPYFILE_ACL) == 0 && attributes(in, out);
	step();
	ok = ok && fchown(out, st.st_uid, st.st_gid) == 0 && fchmod(out, st.st_mode & 07777) == 0 &&
	    futimens(out, (struct timespec[]){st.st_atimespec, st.st_mtimespec}) == 0 && fchflags(out, st.st_flags & ~NOT_SET) == 0 && fsync(out) == 0;
	step();
	ok = ok && rename(part, to) == 0;
	step();
	if (!ok) {
		say("cannot copy %s: %s\n", from, strerror(errno));
	}
	close(in);
	close(out);
	return ok;
}

// Every file of the template that the volume holds itself (KEEP of make-macos-data-seed.py; the others are links into the template, and all
// directories and links are in the seed). How many there are, and in `wrong` how many of them did not go well.
static int
walk(visit *each, int *wrong)
{
	char *trees[] = {TEMPLATE "/private", TEMPLATE "/Users", TEMPLATE "/Library/Preferences", TEMPLATE "/Library/Keychains", NULL};
	int files = 0;
	*wrong = 0;
	FTS *fts = fts_open(trees, FTS_PHYSICAL | FTS_NOCHDIR, NULL);
	FTSENT *entry = NULL;
	for (; fts != NULL && (errno = 0, entry = fts_read(fts)) != NULL;) {
		char to[PATH_MAX];
		switch (entry->fts_info) {
		case FTS_D: case FTS_DP: case FTS_SL: case FTS_SLNONE:
			break;
		case FTS_F:
			files++;
			snprintf(to, sizeof to, DATA "%s", entry->fts_path + strlen(TEMPLATE));
			*wrong += !each(entry->fts_path, to);
			break;
		default:        // not readable, or of a kind the template never had
			say("cannot read %s: %s\n", entry->fts_path, strerror(entry->fts_errno));
			++*wrong;
		}
	}
	if (fts == NULL || errno != 0) {
		say("cannot read the template: %s\n", strerror(errno));
		++*wrong;
	}
	if (fts != NULL) {
		fts_close(fts);
	}
	return files;
}

// On the medium. sync() and fsync() stop in the write cache of the kernel's block device; only this goes through it.
static bool
settle(void)
{
	int fd = open(DATA "/private/var/db", O_RDONLY | O_DIRECTORY);
	step();
	bool ok = fd >= 0 && fcntl(fd, F_FULLFSYNC) == 0;
	step();
	if (!ok) {
		say("cannot flush the Data volume: %s\n", strerror(errno));
	}
	close(fd);
	return ok;
}

// Back to Android, with the reason on the screen for half a minute first: the kernel writes its own last lines over it, and resets 5 s later.
// It does so only with wuji-autoreset above 0 (check-image-tables.py sees to it); otherwise reboot() never returns.
static int
stop(const char *why)
{
	say("%s\nwuji first boot: back to Android in 30 s, the next boot starts over\n", why);
	fflush(stderr);
	settle();
	sleep(30);
	reboot(RB_AUTOBOOT);
	return 1;
}

static double
seconds(void)
{
	return (double)clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1e9;
}

#ifdef PROBE
#include "probe.h"
#endif

int
main(int argc, char **argv)
{
	struct stat st;
	int wrong;
	fprintf(stderr, "apfs_boot_util (wuji): phase %s: Data is mounted by the kernel; the read-only root container has no other role volumes\n",
	    argc > 1 ? argv[1] : "?");
	if (argc < 2 || strcmp(argv[1], "2") != 0 || lstat(MARK, &st) != 0) {
		return 0;
	}
#ifdef PROBE
	probe_before();
#endif
	double start = seconds();
	int files = walk(copy, &wrong);
	double copied = seconds();
	bool durable = settle();
	say("copied %d files, %d failed, %.2f s; flushed %s, %.2f s\n", files, wrong, copied - start, durable ? "yes" : "NO", seconds() - copied);
#ifdef PROBE
	probe_after();
	return stop("probe done");
#else
	return stop("this build makes no account yet");
#endif
}
