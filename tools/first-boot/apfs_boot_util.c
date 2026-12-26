// SPDX-License-Identifier: MIT
// Before opendirectoryd starts, finish a new Data volume only while MARK is present.
// A retry copies the same files again. An existing volume keeps its users and homes.
#include <CommonCrypto/CommonDigest.h>
#include <CoreFoundation/CoreFoundation.h>
#include <dirent.h>
#include <uuid/uuid.h>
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
#include <unistd.h>

#ifndef ROOT            // the host test has a tree of its own
#define ROOT ""
#define ROOTLESS "com.apple.rootless"
#endif
#define DATA ROOT "/System/Volumes/Data"
#define TEMPLATE ROOT "/System/Library/Templates/Data"
#define MARK DATA "/private/var/db/.wuji-skeleton"
#define say(...) fprintf(stderr, "wuji first boot: " __VA_ARGS__)

#define NODE "/private/var/db/dslocal/nodes/Default"
#define HOMES TEMPLATE "/Library/User Template/"
#define ADDON DATA "/private/var/ngpu/"
#define ACCOUNT ADDON "setup/account.plist"
#define BLUE ADDON "sbin/bluetoothd"
#ifdef PROBE
#define trace(...) say(__VA_ARGS__)
#else
#define trace(...)
#endif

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

// A retry replaces an unfinished temporary file, never the destination in place.
static int temporary(const char *to, char *part)
{
	if (snprintf(part, PATH_MAX, "%s.wuji-tmp", to) >= PATH_MAX) { errno = ENAMETOOLONG; return -1; }
	if (unlink(part) && errno != ENOENT) return -1;
	return open(part, O_RDWR | O_CREAT | O_EXCL, 0600);
}

static bool copy(const char *from, const char *to, bool home)
{
	char part[PATH_MAX];
	struct stat st;
	int in = open(from, O_RDONLY | O_NOFOLLOW), out = -1;
	bool ok = in >= 0 && fstat(in, &st) == 0 && (out = temporary(to, part)) >= 0;
	ok = ok && fcopyfile(in, out, NULL, COPYFILE_DATA | COPYFILE_ACL) == 0 && attributes(in, out);
	ok = ok && fchown(out, home ? 501 : st.st_uid, home ? 20 : st.st_gid) == 0 && fchmod(out, st.st_mode & 07777) == 0 &&
	    futimens(out, (struct timespec[]){st.st_atimespec, st.st_mtimespec}) == 0 && fchflags(out, st.st_flags & ~NOT_SET) == 0 && fsync(out) == 0;
	ok = ok && rename(part, to) == 0;
	if (!ok) {
		say("cannot copy %s: %s\n", from, strerror(errno));
	}
	close(in);
	close(out);
	return ok;
}

// KEEP directories already exist in the skeleton. Merge both home templates in order.
static int walk(char **trees, const char *prefix, const char *dest, bool home, int *wrong)
{
	int files = 0;
	FTS *fts = fts_open(trees, FTS_PHYSICAL | FTS_NOCHDIR, NULL);
	FTSENT *entry = NULL;
	for (; fts != NULL && (errno = 0, entry = fts_read(fts)) != NULL;) {
		char to[PATH_MAX];
		struct stat st;
		if (snprintf(to, sizeof to, "%s%s", dest, entry->fts_path + strlen(prefix)) >= PATH_MAX) {
			++*wrong;
			continue;
		}
		switch (entry->fts_info) {
		case FTS_D:
			if (home && ((mkdir(to, 0755) && errno != EEXIST) || lstat(to, &st) || !S_ISDIR(st.st_mode) || chown(to, 501, 20))) {
				++*wrong;
				fts_set(fts, entry, FTS_SKIP);
			}
			break;
		case FTS_DP: case FTS_SL: case FTS_SLNONE:
			break;
		case FTS_F:
			files++;
			*wrong += !copy(entry->fts_path, to, home);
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
	bool ok = fd >= 0 && fcntl(fd, F_FULLFSYNC) == 0;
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

// This short-lived process owns the CF objects until exit. Read one bounded regular file or a slice of it.
static CFMutableDataRef load(const char *path, off_t offset, off_t length)
{
	int fd = open(path, O_RDONLY | O_NOFOLLOW | O_NONBLOCK);
	struct stat st;
	CFMutableDataRef data = NULL;
	if (fd < 0) return NULL;
	if (!fstat(fd, &st) && S_ISREG(st.st_mode)) {
		if (!length) length = st.st_size;
		if (length > 0 && length <= 16 * 1024 * 1024 && offset + length <= st.st_size) {
			data = CFDataCreateMutable(NULL, 0);
			CFDataSetLength(data, length);
			if (pread(fd, CFDataGetMutableBytePtr(data), length, offset) != length) data = NULL;
		}
	}
	close(fd);
	return data;
}

static bool matches(CFDataRef data, const uint8_t *digest)
{
	uint8_t actual[32];
	return data && !memcmp(CC_SHA256(CFDataGetBytePtr(data), (CC_LONG)CFDataGetLength(data), actual), digest, 32);
}

static bool save(const char *path, CFDataRef data, const uint8_t *digest)
{
	if (!data) return false;
	char part[PATH_MAX];
	int fd = temporary(path, part);
	if (fd < 0) return false;
	CFIndex size = CFDataGetLength(data);
	bool ok = write(fd, CFDataGetBytePtr(data), size) == size && (!digest || matches(load(part, 0, 0), digest))
	    && !fchown(fd, 0, 0) && !fchmod(fd, digest ? 0755 : 0600) && !fsync(fd);
	ok = !close(fd) && ok && !rename(part, path);
	if (!ok) unlink(part);
	return ok;
}

#define KIND(v, t) ((v) && CFGetTypeID(v) == CF##t##GetTypeID())
#define GET(d, k) CFDictionaryGetValue(d, CFSTR(k))
static CFPropertyListRef plist(CFDataRef bytes)
{
	return bytes ? CFPropertyListCreateWithData(NULL, bytes, kCFPropertyListMutableContainers, NULL, NULL) : NULL;
}

static CFTypeRef one(CFDictionaryRef d, CFStringRef key)
{
	CFArrayRef a = CFDictionaryGetValue(d, key);
	return KIND(a, Array) && CFArrayGetCount(a) == 1 ? CFArrayGetValueAtIndex(a, 0) : NULL;
}

static bool unused(const char *dir, const char *name)
{
	DIR *d = opendir(dir);
	if (!d) return false;
	struct dirent *e;
	while ((errno = 0, e = readdir(d)) && strcasecmp(e->d_name, name)) {}
	bool ok = !e && !errno;
	closedir(d);
	return ok;
}

static bool valid(CFDictionaryRef user, char name[33], char file[40])
{
	if (!KIND(user, Dictionary) || CFDictionaryGetCount(user) != 13) return false;
	CFStringRef n = one(user, CFSTR("name")), guid = one(user, CFSTR("generateduid"));
	char id[37], home[40];
	uuid_t uuid;
	if (!KIND(n, String) || !CFStringGetCString(n, name, 33, kCFStringEncodingASCII) ||
	    name[0] < 'a' || name[0] > 'z' || (CFIndex)strlen(name) != CFStringGetLength(n) ||
	    strspn(name, "abcdefghijklmnopqrstuvwxyz0123456789_-") != strlen(name) ||
	    !KIND(guid, String) || !CFStringGetCString(guid, id, sizeof id, kCFStringEncodingASCII) || uuid_parse(id, uuid)) return false;
	snprintf(home, sizeof home, "/Users/%s", name);
	snprintf(file, 40, "%s.plist", name);
	if (!unused(TEMPLATE NODE "/users", file) || !unused(TEMPLATE "/Users", name)) return false;
	CFStringRef keys[] = {CFSTR("realname"), CFSTR("_writers_passwd"), CFSTR("_writers_realname"), CFSTR("_writers_hint"),
	    CFSTR("uid"), CFSTR("gid"), CFSTR("shell"), CFSTR("passwd"), CFSTR("authentication_authority"), CFSTR("home")};
	CFStringRef values[] = {n, n, n, n, CFSTR("501"), CFSTR("20"), CFSTR("/bin/zsh"), CFSTR("********"),
	    CFSTR(";ShadowHash;HASHLIST:<SALTED-SHA512-PBKDF2>"), CFStringCreateWithCString(NULL, home, kCFStringEncodingASCII)};
	for (size_t i = 0; i < sizeof keys / sizeof *keys; i++) {
		CFTypeRef value = one(user, keys[i]);
		if (!value || !CFEqual(value, values[i])) return false;
	}
	CFDataRef shadow = one(user, CFSTR("ShadowHashData"));
	CFDictionaryRef hashes = KIND(shadow, Data) ? plist(shadow) : NULL;
	CFDictionaryRef h = KIND(hashes, Dictionary) ? GET(hashes, "SALTED-SHA512-PBKDF2") : NULL;
	if (!KIND(h, Dictionary)) return false;
	CFDataRef salt = GET(h, "salt"), entropy = GET(h, "entropy");
	CFNumberRef count = GET(h, "iterations");
	int rounds;
	return KIND(salt, Data) && CFDataGetLength(salt) == 32 && KIND(entropy, Data) && CFDataGetLength(entropy) == 128 &&
	    KIND(count, Number) && CFNumberGetValue(count, kCFNumberIntType, &rounds) && rounds == 50000;
}

static bool home_directory(const char *home)
{
	char *templates[] = {HOMES "Non_localized", HOMES "English.lproj", NULL};
	int wrong = 0;
	for (int i = 0; templates[i]; i++) {
		char *tree[] = {templates[i], NULL};
		walk(tree, tree[0], home, true, &wrong);
	}
	char path[PATH_MAX];
	if (wrong || chmod(home, 0750)) return false;
	snprintf(path, sizeof path, "%s/.skipbuddy", home);
	int fd = open(path, O_WRONLY | O_CREAT | O_NOFOLLOW, 0644);
	if (fd < 0 || fchown(fd, 501, 20) || close(fd)) return false;
	const char *private[] = {"Desktop", "Documents", "Downloads", "Library", "Movies", "Music", "Pictures", NULL};
	for (int i = 0; private[i]; i++) {
		snprintf(path, sizeof path, "%s/%s", home, private[i]);
		if (chmod(path, 0700)) return false;
	}
	CFArrayRef rules = plist(load(HOMES "__permissions.plist", 0, 0));
	if (!KIND(rules, Array)) return false;
	for (CFIndex i = 0; i < CFArrayGetCount(rules); i++) {
		CFDictionaryRef rule = CFArrayGetValueAtIndex(rules, i);
		if (!KIND(rule, Dictionary) || !GET(rule, "Command")) return false;
		if (!CFEqual(GET(rule, "Command"), CFSTR("CHMOD"))) continue;
		CFArrayRef paths = GET(rule, "Paths");
		CFStringRef arg = GET(rule, "Argument");
		char mode[5], rel[PATH_MAX];
		if (!KIND(paths, Array) || !KIND(arg, String) || !CFStringGetCString(arg, mode, sizeof mode, kCFStringEncodingASCII) ||
		    strspn(mode, "01234567") != 4) return false;
		for (CFIndex j = 0; j < CFArrayGetCount(paths); j++) {
			CFStringRef item = CFArrayGetValueAtIndex(paths, j);
			if (!KIND(item, String) || !CFStringGetCString(item, rel, sizeof rel, kCFStringEncodingUTF8) ||
			    *rel != '/' || strstr(rel, "..") || snprintf(path, sizeof path, "%s%s", home, rel) >= PATH_MAX ||
			    chmod(path, (mode_t)strtol(mode, NULL, 8))) return false;
		}
	}
	return true;
}

static bool group(const char *path, CFDictionaryRef user)
{
	CFMutableDictionaryRef d = (CFMutableDictionaryRef)plist(load(path, 0, 0));
	if (!KIND(d, Dictionary)) return false;
	CFStringRef keys[] = {CFSTR("users"), CFSTR("groupmembers")};
	CFTypeRef members[] = {one(user, CFSTR("name")), one(user, CFSTR("generateduid"))};
	for (int i = 0; i < 2; i++) {
		CFMutableArrayRef list = (CFMutableArrayRef)CFDictionaryGetValue(d, keys[i]);
		if (!list) {
			list = CFArrayCreateMutable(NULL, 0, &kCFTypeArrayCallBacks);
			CFDictionarySetValue(d, keys[i], list);
		}
		if (!KIND(list, Array)) return false;
		for (CFIndex j = CFArrayGetCount(list); j-- > 0;)
			if (CFEqual(CFArrayGetValueAtIndex(list, j), members[i])) CFArrayRemoveValueAtIndex(list, j);
		CFArrayAppendValue(list, members[i]);
	}
	return save(path, CFPropertyListCreateData(NULL, d, kCFPropertyListBinaryFormat_v1_0, 0, NULL), NULL);
}

// Little endian. Replace the signature around its original XML and DER entitlements.
static bool bluetooth(void)
{
	struct patch { char magic[8]; uint8_t source[32], result[32]; uint32_t offset, length, runs, total, origin, dest, size; } h;
	CFDataRef patch = load(ADDON "setup/bluetoothd.diff", 0, 0);
	if (!patch) return errno == ENOENT;
	size_t left = CFDataGetLength(patch);
	if (left < sizeof h) return false;
	const uint8_t *p = CFDataGetBytePtr(patch);
	memcpy(&h, p, sizeof h);
	p += sizeof h;
	left -= sizeof h;
	if (memcmp(h.magic, "WUJIBTD2", 8) || !h.length || h.total < h.length || h.total > 16 * 1024 * 1024 ||
	    h.origin > h.length || h.size > h.length - h.origin || h.dest > h.total || h.size > h.total - h.dest) return false;
	// Do not look up the union path until a stale upper file is gone.
	if (matches(load(BLUE, 0, 0), h.result)) return true;
	if (unlink(BLUE) && errno != ENOENT) return false;
	CFMutableDataRef data = load(ROOT "/usr/sbin/bluetoothd", h.offset, h.length);
	if (!matches(data, h.source)) return false;
	CFDataSetLength(data, h.total);
	uint8_t *bytes = CFDataGetMutableBytePtr(data);
	memset(bytes + h.length, 0, h.total - h.length);
	memmove(bytes + h.dest, bytes + h.origin, h.size);
	for (uint32_t i = 0; i < h.runs; ++i) {
		uint32_t pair[2];
		if (left < sizeof pair) return false;
		memcpy(pair, p, sizeof pair);
		p += sizeof pair;
		left -= sizeof pair;
		if (pair[0] > h.total || pair[1] > h.total - pair[0] || pair[1] > left) return false;
		memcpy(bytes + pair[0], p, pair[1]);
		p += pair[1];
		left -= pair[1];
	}
	if (left || !save(BLUE, data, h.result)) return false;
	trace("bluetoothd installed and verified\n");
	return true;
}

int main(int argc, char **argv)
{
	if (argc < 2 || strcmp(argv[1], "2")) return 0;
	trace("phase 2\n");
	struct stat st;
	if (lstat(MARK, &st) == 0) {
		char name[33], file[40], home[PATH_MAX], path[PATH_MAX];
		if (!S_ISREG(st.st_mode) || st.st_size) return stop("invalid Data volume marker");
		if (lstat(ACCOUNT, &st) || !S_ISREG(st.st_mode) || (st.st_mode & 07777) != 0600 || st.st_uid != geteuid())
			return stop("missing or unprotected account, rebuild the first image");
		CFDataRef record = load(ACCOUNT, 0, 0);
		CFDictionaryRef user = plist(record);
		if (!valid(user, name, file)) return stop("missing or invalid account, rebuild the first image");
		snprintf(home, sizeof home, DATA "/Users/%s", name);
		snprintf(path, sizeof path, DATA NODE "/users/%s", file);
		char *trees[] = {TEMPLATE "/private", TEMPLATE "/Users", TEMPLATE "/Library/Preferences", TEMPLATE "/Library/Keychains", NULL};
		int wrong = 0, files = walk(trees, TEMPLATE, DATA, false, &wrong);
		say("copied %d files, %d failed\n", files, wrong);
		if (files != 573 || wrong) return stop("incomplete Data template, check system image and free space");
		if (!home_directory(home)) return stop("cannot prepare user home");
		if (!group(DATA NODE "/groups/admin.plist", user) || !group(DATA NODE "/groups/staff.plist", user))
			return stop("cannot update admin and staff");
		if (!save(path, record, NULL)) return stop("cannot write user record");
		trace("home, groups and account ready\n");
		if (!settle() || unlink(MARK) || !settle()) return stop("cannot commit Data volume");
		trace("Data committed, marker removed\n");
	} else if (errno != ENOENT) return stop("cannot check Data volume marker");
	if (!unlink(ACCOUNT)) {
		if (!settle()) return stop("cannot flush account cleanup");
		trace("setup account removed\n");
	} else if (errno != ENOENT) say("cannot remove setup account\n");
	if (!bluetooth()) say("bluetoothd unavailable, check addon and system versions\n");
	return 0;
}
