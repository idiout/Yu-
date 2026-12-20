// IR Beam - record and send infrared on the Nintendo 3DS family (libctru, ir:USER service)
//
// How it works (read README.md first!):
//   The 3DS IR port is an IrDA-style serial transceiver, not a TV-remote receiver.
//   * RECORD  = capture the raw byte stream the transceiver produces (+ timing between chunks)
//   * REPLAY  = send those bytes back out at the same bit rate
//   * NEC/SIRC = synthesise a ~38 kHz modulated remote-control frame out of 0x55 bytes
//                (0x55 at 8N1 alternates every bit, so the LED toggles at baud/2)
//
// Controls are shown on screen. START quits.

#include <3ds.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <malloc.h>
#include <dirent.h>
#include <sys/stat.h>

#define SHMEM_SIZE   0x1000
#define MAX_CHUNK    256          // max bytes per recv chunk
#define MAX_CHUNKS   1024         // max chunks per capture
#define CAP_DIR      "sdmc:/3ds/irbeam"
#define BURST_BYTE   0x55         // 8N1 frame = 0101010101 -> carrier at baud/2
#define IDLE_BYTE    0xFF         // no carrier (one short start-bit blip per byte)
#define MAX_FILES    64
#define NAME_LEN     48

// ---------------------------------------------------------------- state

static PrintConsole topScr, botScr;
static u32 *shmem = NULL;
static bool ir_ok = false;
static char status[120] = "Ready.";

// settings
static u8  g_rate  = 5;           // IRU_SetBitRate value 3..9 = 115200, 96000, 72000, 48000, 36000, 24000, 18000 baud
static u8  g_flag  = 0;           // flag argument of the recv transfer (meaning not documented)
static u16 g_chunk = 32;          // bytes per recv transfer

// The IR chip only accepts values 3..9; baud = 1,152,000 / divisor (other values give error E0E10FED).
static u32 baud_of(u8 v)
{
	static const u8 divisor[10] = { 0, 0, 0, 10, 12, 16, 24, 32, 48, 64 };
	return (v >= 3 && v <= 9) ? 1152000u / divisor[v] : 72000u;
}

// capture storage
static u32 cap_gap[MAX_CHUNKS];                 // idle microseconds before this chunk
static u16 cap_len[MAX_CHUNKS];
static u8  cap_data[MAX_CHUNKS][MAX_CHUNK];
static volatile u32 ncaps = 0, cap_bytes = 0;

// recorder thread
static volatile bool rec_run = false, rec_active = false;
static volatile Result rec_err = 0;
static bool recv_stuck = false;

static bool dirty = true;   // screens are redrawn only when something changed
static void setstatus(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
#include <stdarg.h>
static void setstatus(const char *fmt, ...)
{
	dirty = true;
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(status, sizeof status, fmt, ap);
	va_end(ap);
}

// ---------------------------------------------------------------- recording

static void rec_thread(void *arg)
{
	(void)arg;
	u8 buf[MAX_CHUNK];
	u64 last = svcGetSystemTick();

	while (rec_run) {
		u32 got = 0;
		Result r = iruRecvData(buf, g_chunk, g_flag, &got, true);
		u64 now = svcGetSystemTick();
		if (R_FAILED(r)) { rec_err = r; break; }
		if (got > g_chunk) got = g_chunk;

		if (got && rec_run && ncaps < MAX_CHUNKS) {
			u32 i = ncaps;
			u64 delta = (now - last) * 1000000ULL / SYSCLOCK_ARM11;
			u64 dur   = (u64)got * 10ULL * 1000000ULL / baud_of(g_rate);
			u64 gap   = (i == 0 || delta <= dur) ? 0 : delta - dur;
			if (gap > 60000000ULL) gap = 60000000ULL;
			cap_gap[i] = (u32)gap;
			cap_len[i] = (u16)got;
			memcpy(cap_data[i], buf, got);
			cap_bytes += got;
			ncaps = i + 1;
		}
		last = now;
	}
	rec_active = false;
}

static void rec_begin(void)
{
	ncaps = 0; cap_bytes = 0; rec_err = 0;
	rec_run = true; rec_active = true;
	s32 prio = 0x30;
	svcGetThreadPriority(&prio, CUR_THREAD_HANDLE);
	Thread t = threadCreate(rec_thread, NULL, 16 * 1024, prio - 1, -2, true);
	if (!t) {
		rec_run = false; rec_active = false;
		setstatus("Could not start recorder thread.");
	}
}

// Stop recording. A pending blocking recv cannot be cancelled directly, so if it does not
// return by itself we bounce the IR session to knock it loose.
static void rec_end(void)
{
	rec_run = false;
	for (int i = 0; i < 50 && rec_active; i++) svcSleepThread(10000000LL);
	if (rec_active) {
		IRU_Shutdown();
		IRU_Initialize();
		IRU_SetBitRate(g_rate);
		for (int i = 0; i < 50 && rec_active; i++) svcSleepThread(10000000LL);
	}
	if (rec_active) recv_stuck = true;
}

// ---------------------------------------------------------------- capture files
// "IRC1" | u8 rate | u8 flag | u16 count | count x { u32 gap_us | u16 len | len bytes }

static void make_path(char *out, size_t n, const char *file) { snprintf(out, n, "%s/%s", CAP_DIR, file); }

static bool file_exists(const char *file)
{
	char p[160];
	make_path(p, sizeof p, file);
	FILE *f = fopen(p, "rb");
	if (f) { fclose(f); return true; }
	return false;
}

// Keep letters, digits, space, '_' and '-'; at most 24 characters; never empty.
static void clean_name(char *dst, const char *src, size_t n)
{
	size_t k = 0;
	for (; *src && k < n - 1 && k < 24; src++)
		if (isalnum((unsigned char)*src) || *src == ' ' || *src == '_' || *src == '-') dst[k++] = *src;
	while (k && dst[k - 1] == ' ') k--;
	dst[k] = 0;
	char *p = dst;
	while (*p == ' ') p++;
	if (p != dst) memmove(dst, p, strlen(p) + 1);
	if (!dst[0]) snprintf(dst, n, "beam");
}

// "<name><ext>", or "<name> 2<ext>", "<name> 3<ext>"... if that file already exists.
static void unique_file(const char *name, const char *ext, char *out, size_t n)
{
	snprintf(out, n, "%s%s", name, ext);
	for (int i = 2; i < 1000 && file_exists(out); i++) snprintf(out, n, "%s %d%s", name, i, ext);
}

// On-screen keyboard. Returns false if cancelled.
static bool ask_name(const char *initial, char *out, size_t n)
{
	SwkbdState kb;
	char raw[64] = "";
	swkbdInit(&kb, SWKBD_TYPE_NORMAL, 2, 24);
	swkbdSetInitialText(&kb, initial);
	swkbdSetHintText(&kb, "Name this IR beam");
	swkbdSetButton(&kb, SWKBD_BUTTON_LEFT, "Cancel", false);
	swkbdSetButton(&kb, SWKBD_BUTTON_RIGHT, "Save", true);
	swkbdSetValidation(&kb, SWKBD_NOTEMPTY_NOTBLANK, 0, 0);
	SwkbdButton b = swkbdInputText(&kb, raw, sizeof raw);
	dirty = true;
	if (b != SWKBD_BUTTON_RIGHT) return false;
	clean_name(out, raw, n);
	return true;
}

static bool save_cap_as(const char *name, char *outfile, size_t n)
{
	u32 cnt = ncaps;
	if (cnt == 0) return false;
	char path[160];
	unique_file(name, ".irc", outfile, n);
	make_path(path, sizeof path, outfile);
	FILE *f = fopen(path, "wb");
	if (!f) return false;
	u16 c16 = (u16)cnt;
	fwrite("IRC1", 1, 4, f);
	fputc(g_rate, f);
	fputc(g_flag, f);
	fwrite(&c16, 2, 1, f);
	for (u32 k = 0; k < cnt; k++) {
		fwrite(&cap_gap[k], 4, 1, f);
		fwrite(&cap_len[k], 2, 1, f);
		fwrite(cap_data[k], 1, cap_len[k], f);
	}
	fclose(f);
	return true;
}

static bool save_code(bool is_sirc, int addr, int cmd, const char *name, char *outfile, size_t n)
{
	char path[160];
	unique_file(name, ".irk", outfile, n);
	make_path(path, sizeof path, outfile);
	FILE *f = fopen(path, "w");
	if (!f) return false;
	fprintf(f, "IRK1 %s %d %d\n", is_sirc ? "SIRC" : "NEC", addr, cmd);
	fclose(f);
	return true;
}

static bool load_cap(const char *name)
{
	char path[160];
	snprintf(path, sizeof path, "%s/%s", CAP_DIR, name);
	FILE *f = fopen(path, "rb");
	if (!f) return false;
	char magic[4]; u16 cnt = 0; int rate, flag;
	bool ok = fread(magic, 1, 4, f) == 4 && !memcmp(magic, "IRC1", 4);
	rate = fgetc(f); flag = fgetc(f);
	ok = ok && rate >= 3 && rate <= 9 && flag >= 0 && fread(&cnt, 2, 1, f) == 1 && cnt <= MAX_CHUNKS;
	u32 total = 0;
	for (u32 k = 0; ok && k < cnt; k++) {
		u32 gap; u16 len;
		if (fread(&gap, 4, 1, f) != 1 || fread(&len, 2, 1, f) != 1 || len > MAX_CHUNK ||
		    fread(cap_data[k], 1, len, f) != len) { ok = false; break; }
		cap_gap[k] = gap; cap_len[k] = len; total += len;
	}
	fclose(f);
	if (!ok) return false;
	g_rate = (u8)rate; g_flag = (u8)flag;
	ncaps = cnt; cap_bytes = total;
	return true;
}

static bool has_ext(const char *f, const char *ext)
{
	size_t l = strlen(f), e = strlen(ext);
	return l > e && !strcmp(f + l - e, ext);
}

static int cmp_names(const void *a, const void *b) { return strcmp((const char *)a, (const char *)b); }

// Saved beams: captures (.irc) and remote codes (.irk), sorted by name.
static int list_lib(char names[][NAME_LEN], int max)
{
	DIR *d = opendir(CAP_DIR);
	if (!d) return 0;
	int n = 0;
	struct dirent *e;
	while (n < max && (e = readdir(d))) {
		if ((has_ext(e->d_name, ".irc") || has_ext(e->d_name, ".irk")) && strlen(e->d_name) < NAME_LEN)
			strcpy(names[n++], e->d_name);
	}
	closedir(d);
	qsort(names, n, NAME_LEN, cmp_names);
	return n;
}

// .irk = one line of text: IRK1 <NEC|SIRC|SAMSUNG> <address> <command> (decimal)
static bool load_code(const char *file, int *proto, int *addr, int *cmd)
{
	char path[160], kind[8] = "";
	make_path(path, sizeof path, file);
	FILE *f = fopen(path, "r");
	if (!f) return false;
	int n = fscanf(f, "IRK1 %7s %d %d", kind, addr, cmd);
	fclose(f);
	if (n != 3) return false;
	*proto = !strcmp(kind, "NEC") ? 0 : !strcmp(kind, "SIRC") ? 1 : !strcmp(kind, "SAMSUNG") ? 2 : -1;
	if (*proto < 0) return false;
	*addr &= *proto == 1 ? 31 : 255;
	*cmd  &= *proto == 1 ? 127 : 255;
	return true;
}

// ---------------------------------------------------------------- sending

static Result replay_cap(void)
{
	Result r = IRU_SetBitRate(g_rate);
	if (R_FAILED(r)) return r;
	for (u32 i = 0; i < ncaps; i++) {
		if (i && cap_gap[i]) svcSleepThread((s64)cap_gap[i] * 1000LL);
		r = iruSendData(cap_data[i], cap_len[i], true);
		if (R_FAILED(r)) return r;
	}
	return 0;
}

// Turn alternating mark/space durations (microseconds, first entry is a mark) into a byte
// stream: marks -> 0x55 (38 kHz-ish carrier), spaces -> 0xFF. Resolution is one byte time
// (10 bit times, ~130 us at the default rate). pad_us extends the frame with idle.
static int build_frame(u8 *out, int max, const u16 *t, int nt, u32 pad_us)
{
	double bus = 1e7 / (double)baud_of(g_rate);   // microseconds per byte
	double cum = 0;
	int pos = 0;
	for (int i = 0; i < nt; i++) {
		cum += t[i];
		int end = (int)(cum / bus + 0.5);
		u8 v = (i % 2 == 0) ? BURST_BYTE : IDLE_BYTE;
		while (pos < end && pos < max) out[pos++] = v;
	}
	if (pad_us) {
		int end = (int)((double)pad_us / bus + 0.5);
		while (pos < end && pos < max) out[pos++] = IDLE_BYTE;
	}
	if (pos < max) out[pos++] = IDLE_BYTE;
	return pos;
}

static Result send_nec(int addr, int cmd)
{
	u16 t[80]; int n = 0;
	u8 b[4] = { (u8)addr, (u8)~addr, (u8)cmd, (u8)~cmd };
	t[n++] = 9000; t[n++] = 4500;
	for (int i = 0; i < 4; i++)
		for (int bit = 0; bit < 8; bit++) {
			t[n++] = 560;
			t[n++] = ((b[i] >> bit) & 1) ? 1690 : 560;
		}
	t[n++] = 560;
	static u8 buf[1024];
	int len = build_frame(buf, sizeof buf, t, n, 0);
	Result r = IRU_SetBitRate(g_rate);
	if (R_FAILED(r)) return r;
	return iruSendData(buf, len, true);
}

// Samsung TV remotes: NEC-like, but a 4.5 ms + 4.5 ms header and the address byte sent twice.
static Result send_samsung(int addr, int cmd)
{
	u16 t[80]; int n = 0;
	u8 b[4] = { (u8)addr, (u8)addr, (u8)cmd, (u8)~cmd };
	t[n++] = 4500; t[n++] = 4500;
	for (int i = 0; i < 4; i++)
		for (int bit = 0; bit < 8; bit++) {
			t[n++] = 560;
			t[n++] = ((b[i] >> bit) & 1) ? 1690 : 560;
		}
	t[n++] = 560;
	static u8 buf[1024];
	int len = build_frame(buf, sizeof buf, t, n, 0);
	Result r = IRU_SetBitRate(g_rate);
	if (R_FAILED(r)) return r;
	return iruSendData(buf, len, true);
}

static Result send_sirc12(int addr, int cmd)
{
	u16 t[40]; int n = 0;
	t[n++] = 2400; t[n++] = 600;
	for (int i = 0; i < 7; i++) { t[n++] = ((cmd >> i) & 1) ? 1200 : 600; t[n++] = 600; }
	for (int i = 0; i < 5; i++) { t[n++] = ((addr >> i) & 1) ? 1200 : 600; t[n++] = 600; }
	static u8 one[512], buf[1536];
	int len = build_frame(one, sizeof one, t, n, 45000);   // frames repeat every 45 ms
	for (int k = 0; k < 3; k++) memcpy(buf + k * len, one, len);
	Result r = IRU_SetBitRate(g_rate);
	if (R_FAILED(r)) return r;
	return iruSendData(buf, len * 3, true);
}

// ---------------------------------------------------------------- UI

typedef enum { S_MENU, S_RECORD, S_REPLAY, S_NEC, S_SIRC, S_TEST, S_SETTINGS } Screen;
typedef struct { int field, addr, cmd; } Code;

static const char *menu_items[] = {
	"Record IR",
	"Saved beams (send/rename/delete)",
	"Send NEC code (TV/stereo remotes)",
	"Send Sony SIRC-12 code",
	"Carrier test (point a phone camera at it)",
	"Settings",
};
#define N_MENU 6

static void hex_line(const u8 *d, int n)
{
	for (int i = 0; i < n; i++) printf("%02X ", d[i]);
	printf("\n");
}

static void draw_top(void)
{
	consoleSelect(&topScr);
	consoleClear();
	printf("\x1b[1;1H IR BEAM - record & send infrared\n");
	printf(" ------------------------------------------\n");
	printf(" IR service : %s\n", ir_ok ? "ready" : "NOT AVAILABLE");
	printf(" Bit rate   : value %u (~%lu baud)\n", g_rate, (unsigned long)baud_of(g_rate));
	printf(" Carrier    : ~%.1f kHz\n", (double)baud_of(g_rate) / 2000.0);
	printf(" Recv       : chunk %u bytes, flag %u\n", g_chunk, g_flag);
	printf(" Capture    : %lu chunks / %lu bytes\n", (unsigned long)ncaps, (unsigned long)cap_bytes);
	printf("\n %s\n", status);
	if (recv_stuck) printf("\n Recv is stuck: restart the app to record.\n");
	printf("\x1b[29;1H START = quit");
}

int main(void)
{
	gfxInitDefault();
	consoleInit(GFX_TOP, &topScr);
	consoleInit(GFX_BOTTOM, &botScr);

	mkdir("sdmc:/3ds", 0777);
	mkdir(CAP_DIR, 0777);

	shmem = memalign(0x1000, SHMEM_SIZE);
	if (shmem) {
		Result r = iruInit(shmem, SHMEM_SIZE);   // also calls IRU_Initialize
		ir_ok = R_SUCCEEDED(r);
		if (!ir_ok) setstatus("iruInit failed: %08lX", (unsigned long)r);
		else {
			r = IRU_SetBitRate(g_rate);
			if (R_FAILED(r)) setstatus("SetBitRate failed: %08lX", (unsigned long)r);
		}
	} else {
		setstatus("Out of memory.");
	}

	Screen scr = S_MENU;
	int sel = 0;
	Code nec = { 0, 0x00, 0x00 }, sirc = { 0, 1, 0x15 };
	char names[MAX_FILES][NAME_LEN];
	int nnames = 0, fsel = 0, setsel = 0, del_pending = -1;

	while (aptMainLoop()) {
		hidScanInput();
		u32 kd = hidKeysDown(), kh = hidKeysHeld();
		if (kd & KEY_START) break;

		// ---- input + bottom-screen content per screen
		switch (scr) {
		case S_MENU:
			if (kd & KEY_DOWN) sel = (sel + 1) % N_MENU;
			if (kd & KEY_UP)   sel = (sel + N_MENU - 1) % N_MENU;
			if (kd & KEY_A) {
				if (!ir_ok && sel != 5) { setstatus("IR service is not available."); break; }
				switch (sel) {
				case 0:
					if (recv_stuck) { setstatus("Recv is stuck, restart the app."); break; }
					rec_begin();
					if (rec_active) { setstatus("Recording... B = stop & save"); scr = S_RECORD; }
					break;
					case 1:
						nnames = list_lib(names, MAX_FILES); fsel = 0; del_pending = -1;
						setstatus(nnames ? "A = send, X = rename, Y = delete" : "Nothing saved yet in " CAP_DIR);
						scr = S_REPLAY; break;
				case 2: scr = S_NEC;  setstatus("Edit the code, A = send"); break;
				case 3: scr = S_SIRC; setstatus("Edit the code, A = send"); break;
				case 4:
					if (recv_stuck) { setstatus("Recv is stuck, restart the app."); break; }
					scr = S_TEST; setstatus("Hold A to transmit"); break;
				case 5: scr = S_SETTINGS; setstatus("Left/Right changes a value"); break;
				}
			}
			break;

		case S_RECORD:
			if (rec_err) { setstatus("Recv error %08lX", (unsigned long)rec_err); }
			if (kd & KEY_B) {
				rec_end();
				if (recv_stuck) setstatus("Stopped, but recv is still pending.");
				else if (ncaps == 0) setstatus("Nothing was captured.");
					else {
						char def[40], name[40], fn[NAME_LEN], t[NAME_LEN];
						for (int i = 1; i < 1000; i++) {
							snprintf(def, sizeof def, "Beam %d", i);
							snprintf(t, sizeof t, "%s.irc", def);
							if (!file_exists(t)) break;
						}
						if (!ask_name(def, name, sizeof name)) snprintf(name, sizeof name, "%s", def);   // cancel keeps the default name
						if (save_cap_as(name, fn, sizeof fn)) setstatus("Saved %lu bytes as %s", (unsigned long)cap_bytes, fn);
						else setstatus("Could not save to " CAP_DIR);
					}
				scr = S_MENU;
			}
			break;

			case S_REPLAY:
				if (kd & KEY_B) { scr = S_MENU; break; }
				if (!nnames) break;
				if (kd & KEY_DOWN) { fsel = (fsel + 1) % nnames; del_pending = -1; }
				if (kd & KEY_UP)   { fsel = (fsel + nnames - 1) % nnames; del_pending = -1; }
				if (kd & KEY_A) {
					Result r = 0;
					if (has_ext(names[fsel], ".irk")) {
						int proto, a, c;
						if (!load_code(names[fsel], &proto, &a, &c)) { setstatus("Could not read %s", names[fsel]); break; }
						r = proto == 1 ? send_sirc12(a, c) : proto == 2 ? send_samsung(a, c) : send_nec(a, c);
					} else {
						if (!load_cap(names[fsel])) { setstatus("Could not read %s", names[fsel]); break; }
						r = replay_cap();
					}
					if (R_SUCCEEDED(r)) setstatus("Sent %s", names[fsel]);
					else setstatus("Send failed: %08lX", (unsigned long)r);
				}
				if (kd & KEY_X) {
					char base[NAME_LEN], extbuf[8], name[40], fn[NAME_LEN], oldp[160], newp[160];
					snprintf(base, sizeof base, "%s", names[fsel]);
					char *dot = strrchr(base, '.');
					snprintf(extbuf, sizeof extbuf, "%s", dot ? dot : "");
					if (dot) *dot = 0;
					if (ask_name(base, name, sizeof name) && strcmp(name, base)) {
						unique_file(name, extbuf, fn, sizeof fn);
						make_path(oldp, sizeof oldp, names[fsel]);
						make_path(newp, sizeof newp, fn);
						if (rename(oldp, newp) == 0) setstatus("Renamed to %s", fn);
						else setstatus("Rename failed");
						nnames = list_lib(names, MAX_FILES);
						for (int i = 0; i < nnames; i++) if (!strcmp(names[i], fn)) fsel = i;
					}
				}
				if (kd & KEY_Y) {
					if (del_pending != fsel) {
						del_pending = fsel;
						setstatus("Press Y again to delete %s", names[fsel]);
					} else {
						char path[160];
						make_path(path, sizeof path, names[fsel]);
						if (remove(path) == 0) setstatus("Deleted %s", names[fsel]);
						else setstatus("Could not delete %s", names[fsel]);
						del_pending = -1;
						nnames = list_lib(names, MAX_FILES);
						if (fsel >= nnames) fsel = nnames ? nnames - 1 : 0;
					}
				}
				break;

		case S_NEC:
		case S_SIRC: {
			Code *c = (scr == S_NEC) ? &nec : &sirc;
			int amax = (scr == S_NEC) ? 255 : 31, cmax = (scr == S_NEC) ? 255 : 127;
			int *p = c->field ? &c->cmd : &c->addr;
			int mx = c->field ? cmax : amax;
			if (kd & (KEY_LEFT | KEY_RIGHT)) c->field ^= 1;
			if (kd & KEY_UP)   *p = (*p + 1) & mx;
			if (kd & KEY_DOWN) *p = (*p - 1) & mx;
			if (kd & KEY_R)    *p = (*p + 16) & mx;
			if (kd & KEY_L)    *p = (*p - 16) & mx;
			if (kd & KEY_B) { scr = S_MENU; break; }
			if (kd & KEY_A) {
				Result r = (scr == S_NEC) ? send_nec(c->addr, c->cmd) : send_sirc12(c->addr, c->cmd);
				if (R_SUCCEEDED(r)) setstatus("Sent addr %02X cmd %02X", c->addr, c->cmd);
				else setstatus("Send failed: %08lX", (unsigned long)r);
			}
				if (kd & KEY_Y) {
					char def[40], name[40], fn[NAME_LEN];
					snprintf(def, sizeof def, "%s %02X %02X", scr == S_NEC ? "NEC" : "Sony", c->addr, c->cmd);
					if (ask_name(def, name, sizeof name)) {
						if (save_code(scr == S_SIRC, c->addr, c->cmd, name, fn, sizeof fn)) setstatus("Saved as %s", fn);
						else setstatus("Could not save to " CAP_DIR);
					}
				}
			break;
		}

		case S_TEST:
			if (kd & KEY_B) { scr = S_MENU; break; }
			if (kh & KEY_A) {
				static u8 burst[256];
				memset(burst, BURST_BYTE, sizeof burst);
				Result r = IRU_SetBitRate(g_rate);
				if (R_SUCCEEDED(r)) r = iruSendData(burst, sizeof burst, true);
				if (R_FAILED(r)) setstatus("Send failed: %08lX", (unsigned long)r);
			}
			break;

		case S_SETTINGS:
			if (kd & KEY_B) { scr = S_MENU; break; }
			if (kd & KEY_DOWN) setsel = (setsel + 1) % 3;
			if (kd & KEY_UP)   setsel = (setsel + 2) % 3;
			{
				int d = ((kd & KEY_RIGHT) ? 1 : 0) - ((kd & KEY_LEFT) ? 1 : 0);
				if (kd & KEY_R) d = 10;
				if (kd & KEY_L) d = -10;
				if (d) {
					if (setsel == 0) {
						int v = (int)g_rate + d;
						g_rate = (u8)(v < 3 ? 3 : v > 9 ? 9 : v);
						if (ir_ok) { Result r = IRU_SetBitRate(g_rate);
							if (R_FAILED(r)) setstatus("SetBitRate failed: %08lX", (unsigned long)r); }
					} else if (setsel == 1) {
						g_flag ^= 1;
					} else {
						int v = (int)g_chunk + d * 8;
						g_chunk = (u16)(v < 8 ? 8 : v > MAX_CHUNK ? MAX_CHUNK : v);
					}
				}
			}
			break;
		}

		// ---- draw (only when something changed: the console is single-buffered and tears otherwise)
		static u32 last_n = 0xFFFFFFFFu, last_b = 0xFFFFFFFFu;
		if (kd || last_n != ncaps || last_b != cap_bytes) dirty = true;
		last_n = ncaps; last_b = cap_bytes;
		if (!dirty) { gspWaitForVBlank(); continue; }
		dirty = false;
		gspWaitForVBlank();
		draw_top();
		consoleSelect(&botScr);
		consoleClear();
		switch (scr) {
		case S_MENU:
			printf("\x1b[1;1H MENU   (Up/Down, A = select)\n\n");
			for (int i = 0; i < N_MENU; i++) printf(" %c %s\n", i == sel ? '>' : ' ', menu_items[i]);
			break;
		case S_RECORD:
			printf("\x1b[1;1H RECORDING   (B = stop & save)\n\n");
			printf(" Point the remote at the 3DS IR window\n and press a button.\n\n");
			printf(" Chunks: %lu   Bytes: %lu\n\n", (unsigned long)ncaps, (unsigned long)cap_bytes);
			if (ncaps) {
				u32 i = ncaps - 1; int n = cap_len[i] > 12 ? 12 : cap_len[i];
				printf(" Last chunk:\n ");
				hex_line(cap_data[i], n);
			}
			break;
			case S_REPLAY: {
				printf("\x1b[1;1H SAVED BEAMS   (B = back)\n A send   X rename   Y delete\n\n");
				if (!nnames) printf(" (nothing saved yet)\n");
				int first = fsel > 10 ? fsel - 10 : 0;
				for (int i = first; i < nnames && i < first + 21; i++) {
					char shown[NAME_LEN];
					snprintf(shown, sizeof shown, "%s", names[i]);
					char *dot = strrchr(shown, '.');
					bool code = dot && !strcmp(dot, ".irk");
					if (dot) *dot = 0;
					printf(" %c %-26.26s %s\n", i == fsel ? '>' : ' ', shown, code ? "code" : "rec");
				}
				break;
			}
		case S_NEC:
		case S_SIRC: {
			Code *c = (scr == S_NEC) ? &nec : &sirc;
			printf("\x1b[1;1H %s\n", scr == S_NEC ? "NEC SENDER" : "SONY SIRC-12 SENDER");
			printf(" Left/Right field, Up/Down +-1, L/R +-16\n A = send, Y = save as...\n B = back\n\n");
			printf(" %c Address: %02X\n %c Command: %02X\n", c->field ? ' ' : '>', c->addr, c->field ? '>' : ' ', c->cmd);
			break;
		}
		case S_TEST:
			printf("\x1b[1;1H CARRIER TEST   (hold A, B = back)\n\n");
			printf(" Sends a continuous ~%.1f kHz burst.\n", (double)baud_of(g_rate) / 2000.0);
			printf(" The LED is invisible, but a phone\n camera shows it as a purple glow.\n");
			break;
		case S_SETTINGS:
			printf("\x1b[1;1H SETTINGS   (Up/Down, Left/Right, L/R x10)\n\n");
			printf(" %c Bit-rate value : %u\n", setsel == 0 ? '>' : ' ', g_rate);
			printf(" %c Recv flag      : %u\n", setsel == 1 ? '>' : ' ', g_flag);
			printf(" %c Recv chunk     : %u\n", setsel == 2 ? '>' : ' ', g_chunk);
			printf("\n Values 3-9 = 115200, 96000, 72000,\n 48000, 36000, 24000, 18000 baud.\n Carrier = baud / 2, so value 5 gives\n 36 kHz (closest to 38 kHz remotes).\n");
			break;
		}

		gfxFlushBuffers();
		gfxSwapBuffers();
		gspWaitForVBlank();
	}

	// A recv that is still blocked in the service would hang iruExit, so only close cleanly if idle.
	if (rec_run) rec_run = false;
	if (!rec_active && ir_ok) iruExit();
	gfxExit();
	return 0;
}
