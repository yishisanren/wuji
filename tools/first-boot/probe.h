// The first trial on the tablet (T417, part one): what only it can answer, printed for work/t417/device/look.py. Not part of the program.
#include <CommonCrypto/CommonDigest.h>
#include <CoreFoundation/CoreFoundation.h>
#include <sys/acl.h>

#define SBIN DATA "/private/var/ngpu/sbin/"
static bool quiet;

// Not acl_to_text(): that asks opendirectoryd for the names, and it does not run yet.
static ssize_t
acl_of(const char *path, char bytes[4096])
{
	acl_t acl = acl_get_link_np(path, ACL_TYPE_EXTENDED);
	ssize_t length = acl ? acl_copy_ext(bytes, acl, 4096) : 0;
	if (acl) {
		acl_free(acl);
	}
	return length;
}

// The attributes one by one, rootless left out; each has to be in the other file with the same value.
static bool
has_attributes_of(const char *a, const char *b)
{
	char names[4096], one[65536], two[65536];
	ssize_t length = listxattr(a, names, sizeof names, XATTR_NOFOLLOW);
	for (char *name = names; length > 0 && name < names + length; name += strlen(name) + 1) {
		ssize_t size = getxattr(a, name, one, sizeof one, 0, XATTR_NOFOLLOW);
		if (strcmp(name, ROOTLESS) != 0 && (size < 0 || getxattr(b, name, two, sizeof two, 0, XATTR_NOFOLLOW) != size || memcmp(one, two, (size_t)size))) {
			return false;
		}
	}
	return length >= 0;
}

static bool
same_bytes(const char *a, const char *b)
{
	static char one[1 << 16], two[1 << 16];
	int x = open(a, O_RDONLY | O_NOFOLLOW), y = open(b, O_RDONLY | O_NOFOLLOW);
	bool ok = x >= 0 && y >= 0;
	for (ssize_t n = 1; ok && n > 0;) {
		n = read(x, one, sizeof one);
		ok = n >= 0 && read(y, two, sizeof two) == n && memcmp(one, two, (size_t)n) == 0;
	}
	close(x);
	close(y);
	return ok;
}

static bool
same(const char *from, const char *to)
{
	struct stat a, b;
	const char *why = NULL;
	if (lstat(from, &a) || lstat(to, &b)) {
		why = "missing";
	} else {
		static char one[4096], two[4096];
		ssize_t x = acl_of(from, one), y = acl_of(to, two);
		why = a.st_uid != b.st_uid || a.st_gid != b.st_gid ? "owner" : a.st_mode != b.st_mode ? "mode" :
		    ((a.st_flags & ~NOT_SET) != b.st_flags) ? "flags" : a.st_mtime != b.st_mtime ? "time" : a.st_size != b.st_size ? "size" :
		    x != y || memcmp(one, two, (size_t)x) ? "ACL" : !has_attributes_of(from, to) || !has_attributes_of(to, from) ? "attributes" :
		    !same_bytes(from, to) ? "content" : NULL;
	}
	if (why && !quiet) {
		say("differs (%s): %s\n", why, to);
	}
	return why == NULL;
}

static bool
unusual(const char *from, const char *to)
{
	(void)to;
	struct stat st;
	static char names[4096], bytes[4096];
	ssize_t acl = acl_of(from, bytes);
	ssize_t length = listxattr(from, names, sizeof names, XATTR_NOFOLLOW);
	if (lstat(from, &st) || length < 0 || length > 0 || acl || st.st_nlink != 1 || (st.st_flags & ~UF_COMPRESSED)) {
		for (ssize_t i = 0; i + 1 < length; i++) {
			names[i] = names[i] ? names[i] : ' ';
		}
		say("unusual: flags 0x%x links %d attributes [%s] acl %s: %s\n", st.st_flags, st.st_nlink, length > 0 ? names : "", acl ? "yes" : "no", from);
	}
	return true;
}

// The arm64e slice that bluetoothd is made from, read through /usr/sbin while our own directory lies over it.
static bool
original_bluetoothd(void)
{
	static const uint8_t want[CC_SHA256_DIGEST_LENGTH] = {0x82, 0xe2, 0x44, 0xd5, 0xdc, 0xaf, 0xbc, 0x15, 0x0e, 0x82, 0x04, 0x16, 0xac, 0x70, 0x37, 0xde,
	    0xbc, 0x9d, 0xef, 0x10, 0x6e, 0xae, 0x04, 0x3e, 0xe5, 0x1e, 0xd4, 0xe2, 0xc8, 0x4e, 0x77, 0x21};
	static char buffer[1 << 16];
	uint8_t hash[sizeof want];
	CC_SHA256_CTX context;
	CC_SHA256_Init(&context);
	int fd = open(ROOT "/usr/sbin/bluetoothd", O_RDONLY);
	off_t at = 12795904, end = at + 12475696;
	while (fd >= 0 && at < end) {
		ssize_t n = pread(fd, buffer, (size_t)(end - at < (off_t)sizeof buffer ? end - at : (off_t)sizeof buffer), at);
		if (n <= 0) {
			break;
		}
		CC_SHA256_Update(&context, buffer, (CC_LONG)n);
		at += n;
	}
	close(fd);
	CC_SHA256_Final(hash, &context);
	return memcmp(hash, want, sizeof want) == 0;
}

static bool
new_file_shows(void)
{
	int fd = open(SBIN ".t417-probe", O_WRONLY | O_CREAT | O_TRUNC, 0755);
	bool ok = fd >= 0 && write(fd, "417", 3) == 3;
	close(fd);
	char text[4] = "";
	fd = open(ROOT "/usr/sbin/.t417-probe", O_RDONLY);
	ok = ok && fd >= 0 && read(fd, text, sizeof text) == 3 && memcmp(text, "417", 3) == 0;
	close(fd);
	return unlink(SBIN ".t417-probe") == 0 && ok;
}

static CFIndex
admins(void)
{
	CFURLRef url = CFURLCreateWithFileSystemPath(NULL, CFSTR(TEMPLATE "/private/var/db/dslocal/nodes/Default/groups/admin.plist"), kCFURLPOSIXPathStyle, false);
	CFReadStreamRef stream = CFReadStreamCreateWithFile(NULL, url);
	CFPropertyListRef record = CFReadStreamOpen(stream) ? CFPropertyListCreateWithStream(NULL, stream, 0, kCFPropertyListMutableContainers, NULL, NULL) : NULL;
	CFArrayRef users = record && CFGetTypeID(record) == CFDictionaryGetTypeID() ? CFDictionaryGetValue(record, CFSTR("users")) : NULL;
	return users && CFGetTypeID(users) == CFArrayGetTypeID() ? CFArrayGetCount(users) : -1;
}

static void
probe_before(void)
{
	int wrong;
	struct stat st;
	quiet = true;
	int files = walk(same, &wrong);
	quiet = false;
	say("probe already: %d of %d files are there\n", files - wrong, files);
	say("probe ours: %s\n", lstat(SBIN "bluetoothd", &st) && errno == ENOENT ? "none, ok" : "BAD, there is a bluetoothd in the addon");
	say("probe original: %s\n", original_bluetoothd() ? "ok" : "BAD");
	say("probe union: %s\n", new_file_shows() ? "ok" : "BAD");
	say("probe plist: %ld admins\n", (long)admins());
	walk(unusual, &wrong);
}

static void
probe_after(void)
{
	int wrong, files = walk(same, &wrong);
	say("probe after: %d of %d files are there\n", files - wrong, files);
}
