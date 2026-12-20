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
#include <unistd.h>
#include <malloc.h>
#include <dirent.h>
#include <sys/stat.h>

#define SHMEM_SIZE   0x1000
#define MAX_CHUNK    1024         // max bytes per chunk (one burst)
#define MAX_CHUNKS   256          // max chunks per capture
#define CAP_DIR      "sdmc:/3ds/irbeam"
#define BURST_BYTE   0x55         // 8N1 frame = 0101010101 -> carrier at baud/2
#define IDLE_BYTE    0xFF         // no carrier (one short start-bit blip per byte)
#define MAX_FILES    64
#define NAME_LEN     48
#define LIB_PER      9             // saved-beam rows per page

// ---------------------------------------------------------------- state

static PrintConsole topScr, botScr;
static u32 *shmem = NULL;
static bool ir_ok = false;
static char status[120] = "Ready.";

// settings
static u8  g_rate  = 5;           // IRU_SetBitRate value 3..9 = 115200, 96000, 72000, 48000, 36000, 24000, 18000 baud
static u8  g_flag  = 1;           // saved in capture files; recording always uses variable-length mode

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

static bool dirty = true;
static char cur_dir[40] = "";      // folder being browsed; new saves go here ("" = main folder)
static int test_pat = 0;            // carrier test pattern: 0 = 36 kHz carrier, 1 = solid pulses
static u32 test_sent = 0;
static Result test_last = 0;   // screens are redrawn only when something changed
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

// IR receive runs in "variable length" mode (flag 1): the IR module keeps writing into a ring
// buffer at the start of the shared memory while a byte counter grows. A fixed-length receive
// only completes once that many bytes have arrived, so a short remote burst would never show up.
#define RING_SIZE  0x400
#define IDLE_US    3000        // a pause longer than this starts a new chunk

static u64 last_tick;

// IRU:GetRecvTransferCount (libctru has no wrapper): total bytes received so far
static Result iru_recv_count(u32 *count)
{
	u32 *cb = getThreadCommandBuffer();
	cb[0] = 0x00070000;
	Result r = svcSendSyncRequest(iruGetServHandle());
	if (R_FAILED(r)) return r;
	*count = cb[2];
	return (Result)cb[1];
}

// Append bytes to the current chunk, or start a new chunk after a pause.
static void store_bytes(const u8 *b, u32 n, u64 now)
{
	while (n) {
		u64 idle = (now - last_tick) * 1000000ULL / SYSCLOCK_ARM11;
		if (ncaps == 0 || idle > IDLE_US || cap_len[ncaps - 1] >= MAX_CHUNK) {
			if (ncaps >= MAX_CHUNKS) return;
			u32 i = ncaps;
			if (idle > 60000000ULL) idle = 60000000ULL;
			cap_gap[i] = (i == 0 || idle <= IDLE_US) ? 0 : (u32)idle;
			cap_len[i] = 0;
			ncaps = i + 1;
		}
		u32 i = ncaps - 1;
		u32 take = MAX_CHUNK - cap_len[i];
		if (take > n) take = n;
		memcpy(cap_data[i] + cap_len[i], b, take);
		cap_len[i] += (u16)take;
		cap_bytes += take;
		b += take; n -= take;
		last_tick = now;
	}
}

// Copy bytes [from, to) of the receive stream out of the ring buffer.
static void harvest(u32 from, u32 to)
{
	if (to - from > RING_SIZE) from = to - RING_SIZE;      // overflowed: oldest bytes are lost
	const volatile u8 *ring = (const volatile u8 *)shmem;
	u8 tmp[RING_SIZE];
	for (u32 i = from; i < to; i++) tmp[i - from] = ring[i % RING_SIZE];
	store_bytes(tmp, to - from, svcGetSystemTick());
}

static void rec_thread(void *arg)
{
	(void)arg;
	Handle ev = 0;
	u32 seen = 0, fin = 0;
	IRU_GetRecvFinishedEvent(&ev);
	Result r = IRU_StartRecvTransfer(RING_SIZE, 1);
	if (R_FAILED(r)) { rec_err = r; rec_active = false; return; }
	iru_recv_count(&seen);
	last_tick = svcGetSystemTick();

	while (rec_run) {
		u32 count = 0;
		r = iru_recv_count(&count);
		if (R_FAILED(r)) { rec_err = r; break; }
		if (count > seen) { harvest(seen, count); seen = count; }

		// The event fires on an idle timeout or a transfer error: restart so recording goes on.
		if (ev && svcWaitSynchronization(ev, 0) == 0) {
			svcClearEvent(ev);
			if (R_SUCCEEDED(IRU_WaitRecvTransfer(&fin)) && fin > seen) harvest(seen, fin);
			r = IRU_StartRecvTransfer(RING_SIZE, 1);
			if (R_FAILED(r)) { rec_err = r; break; }
			seen = 0;
			iru_recv_count(&seen);
		}
		svcSleepThread(1000000LL);
	}
	IRU_WaitRecvTransfer(&fin);     // cancel, so later sends and receives are allowed
	if (ev) svcCloseHandle(ev);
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

static void rec_end(void)
{
	rec_run = false;
	for (int i = 0; i < 200 && rec_active; i++) svcSleepThread(10000000LL);
	if (rec_active) recv_stuck = true;
}
// ---------------------------------------------------------------- learn a remote (timing)
// IRU:GetIRLEDRecvState returns the IR receive bit, latched: 1 means a signal was seen since the
// last call. Polling it fast gives the on/off envelope of a remote's bursts, which is what the
// carrier sender needs, instead of the serial-decoded bytes that the raw recorder captures.

#define MAX_MARKS    600
#define LEARN_END_US 40000     // this much quiet after a burst ends the capture
#define MARK_GAP_US  200       // quieter than this inside a burst still counts as one mark
#define MIN_HITS     3         // ignore marks with fewer hits (noise)

static u64 lrn_s[MAX_MARKS], lrn_e[MAX_MARKS];
static u16 lrn_t[MAX_MARKS * 2];
static int lrn_nt = 0;
static volatile u32 lrn_n = 0, lrn_polls = 0, lrn_hits = 0;
static volatile bool lrn_run = false, lrn_active = false, lrn_done = false;
static bool lrn_have = false, lrn_rx = false;      // lrn_rx: also run a receive transfer in the background
static volatile Result lrn_err = 0;
static u64 lrn_t0, lrn_t1;
static u32 lrn_tick = 0;

static void learn_thread(void *arg)
{
	(void)arg;
	const u64 mark_gap = (u64)SYSCLOCK_ARM11 * MARK_GAP_US / 1000000ULL;
	const u64 end_gap  = (u64)SYSCLOCK_ARM11 * LEARN_END_US / 1000000ULL;
	bool in_mark = false;
	u64 ms = 0, last = 0;
	u32 mh = 0, fin = 0;
	Result r;

	if (lrn_rx) {
		r = IRU_StartRecvTransfer(RING_SIZE, 1);
		if (R_FAILED(r)) { lrn_err = r; lrn_rx = false; lrn_active = false; return; }
	}
	lrn_t0 = svcGetSystemTick();
	while (lrn_run) {
		u32 v = 0;
		r = IRU_GetIRLEDRecvState(&v);
		u64 now = svcGetSystemTick();
		if (R_FAILED(r)) { lrn_err = r; break; }
		lrn_polls++;
		if (v) {
			lrn_hits++;
			last = now;
			if (!in_mark) { in_mark = true; ms = now; mh = 0; }
			mh++;
		} else if (in_mark && now - last > mark_gap) {
			if (mh >= MIN_HITS && lrn_n < MAX_MARKS) { lrn_s[lrn_n] = ms; lrn_e[lrn_n] = last; lrn_n++; }
			in_mark = false;
		}
		if (lrn_n >= MAX_MARKS || (!in_mark && lrn_n && now - lrn_e[lrn_n - 1] > end_gap)) { lrn_done = true; break; }
	}
	lrn_t1 = svcGetSystemTick();
	if (lrn_rx) IRU_WaitRecvTransfer(&fin);
	lrn_active = false;
}

static void learn_begin(void)
{
	lrn_n = 0; lrn_polls = 0; lrn_hits = 0; lrn_err = 0;
	lrn_done = false; lrn_have = false; lrn_nt = 0;
	lrn_run = true; lrn_active = true;
	s32 prio = 0x30;
	svcGetThreadPriority(&prio, CUR_THREAD_HANDLE);
	Thread t = threadCreate(learn_thread, NULL, 16 * 1024, prio - 1, -2, true);
	if (!t) { lrn_run = false; lrn_active = false; setstatus("Could not start learn thread."); }
}

static void learn_end(void)
{
	lrn_run = false;
	for (int i = 0; i < 200 && lrn_active; i++) svcSleepThread(10000000LL);
}

// Marks and gaps in microseconds, starting and ending with a mark. Burst edges are only known to
// within one poll interval, so marks are widened and gaps narrowed by the average interval.
static int learn_timings(u16 *t, int max)
{
	u32 n = lrn_n;
	if (!n) return 0;
	double us = 1e6 / (double)SYSCLOCK_ARM11;
	double avg = lrn_polls ? (double)(lrn_t1 - lrn_t0) * us / lrn_polls : 50.0;
	int k = 0;
	for (u32 i = 0; i < n && k + 2 <= max; i++) {
		double m = (double)(lrn_e[i] - lrn_s[i]) * us + avg;
		t[k++] = (u16)(m > 65000 ? 65000 : m);
		if (i + 1 < n) {
			double sp = (double)(lrn_s[i + 1] - lrn_e[i]) * us - avg;
			if (sp < 50) sp = 50;
			t[k++] = (u16)(sp > 65000 ? 65000 : sp);
		}
	}
	return k;
}

// ---------------------------------------------------------------- capture files
// "IRC1" | u8 rate | u8 flag | u16 count | count x { u32 gap_us | u16 len | len bytes }

static void make_path(char *out, size_t n, const char *file)
{
	if (cur_dir[0]) snprintf(out, n, "%s/%s/%s", CAP_DIR, cur_dir, file);
	else snprintf(out, n, "%s/%s", CAP_DIR, file);
}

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
	swkbdSetHintText(&kb, "Enter a name");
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
	make_path(path, sizeof path, name);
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

static bool is_folder_entry(const char *n) { size_t l = strlen(n); return l && n[l - 1] == '/'; }

// Folders first, then files, each sorted by name.
static int cmp_names(const void *a, const void *b)
{
	const char *x = (const char *)a, *y = (const char *)b;
	bool dx = is_folder_entry(x), dy = is_folder_entry(y);
	if (dx != dy) return dx ? -1 : 1;
	return strcmp(x, y);
}

// Saved beams in the current folder: "../" (when inside a folder), folders ("name/") at the top
// level, then captures (.irc), remote codes (.irk) and learned remotes (.irl).
static int list_lib(char names[][NAME_LEN], int max)
{
	char dir[160];
	if (cur_dir[0]) snprintf(dir, sizeof dir, "%s/%s", CAP_DIR, cur_dir);
	else snprintf(dir, sizeof dir, "%s", CAP_DIR);
	DIR *d = opendir(dir);
	if (!d) return 0;
	int n = 0;
	if (cur_dir[0]) strcpy(names[n++], "../");
	int start = n;
	struct dirent *e;
	while (n < max && (e = readdir(d))) {
		size_t l = strlen(e->d_name);
		if (e->d_name[0] == '.') continue;
		char full[240];
		struct stat st;
		snprintf(full, sizeof full, "%s/%s", dir, e->d_name);
		if (stat(full, &st) == 0 && S_ISDIR(st.st_mode)) {
			if (!cur_dir[0] && l + 1 < NAME_LEN) snprintf(names[n++], NAME_LEN, "%s/", e->d_name);   // one level only
		} else if ((has_ext(e->d_name, ".irc") || has_ext(e->d_name, ".irk") || has_ext(e->d_name, ".irl")) && l < NAME_LEN) {
			strcpy(names[n++], e->d_name);
		}
	}
	closedir(d);
	qsort(names + start, n - start, NAME_LEN, cmp_names);
	return n;
}// .irk = one line of text: IRK1 <NEC|SIRC|SAMSUNG> <address> <command> (decimal)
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

// .irl = one line of text: IRL1 <count> <mark_us> <space_us> <mark_us> ...
static int load_learned(const char *file, u16 *t, int max)
{
	char path[160];
	make_path(path, sizeof path, file);
	FILE *f = fopen(path, "r");
	if (!f) return 0;
	int n = 0;
	if (fscanf(f, "IRL1 %d", &n) != 1 || n < 1 || n > max) { fclose(f); return 0; }
	for (int i = 0; i < n; i++) {
		int v;
		if (fscanf(f, "%d", &v) != 1 || v < 1 || v > 65535) { fclose(f); return 0; }
		t[i] = (u16)v;
	}
	fclose(f);
	return n;
}

static bool save_learned(const u16 *t, int n, const char *name, char *outfile, size_t sz)
{
	char path[160];
	unique_file(name, ".irl", outfile, sz);
	make_path(path, sizeof path, outfile);
	FILE *f = fopen(path, "w");
	if (!f) return false;
	fprintf(f, "IRL1 %d", n);
	for (int i = 0; i < n; i++) fprintf(f, " %u", t[i]);
	fputc('\n', f);
	fclose(f);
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

// Send learned mark/space timings through the carrier synthesiser.
static Result send_timings(const u16 *t, int n)
{
	static u8 buf[4096];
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

typedef enum { S_MENU, S_RECORD, S_REPLAY, S_NEC, S_SIRC, S_TEST, S_SETTINGS, S_LEARN } Screen;
typedef struct { int field, addr, cmd; } Code;

static const char *menu_items[] = {
	"Learn a remote (record timing)",
	"Saved beams (send/rename/delete)",
	"Send NEC code (TV/stereo remotes)",
	"Send Sony SIRC-12 code",
	"Carrier test (point a phone camera at it)",
	"Settings",
	"Record raw bytes (advanced)",
};
#define N_MENU 7

static void hex_line(const u8 *d, int n)
{
	for (int i = 0; i < n; i++) printf("%02X ", d[i]);
	printf("\n");
}

// ---- touchscreen: tappable buttons and list rows on the bottom screen (40 x 30 text cells of 8 px)
typedef struct { int x0, y0, x1, y1; u32 key; } Btn;
static Btn btns[16];
static int nbtn = 0;
static int list_row0 = 0, list_stride = 1, list_count = 0, list_first = 0;

// Print a button label at (row, *col) and remember its touch area; a tap acts like pressing `key`.
static void btn(int row, int *col, const char *label, u32 key)
{
	int len = (int)strlen(label);
	printf("\x1b[%d;%dH%s", row, *col, label);
	if (nbtn < 16) {
		Btn b = { (*col - 1) * 8 - 4, (row - 1) * 8 - 3, (*col - 1 + len) * 8 + 4, row * 8 + 3, key };
		btns[nbtn++] = b;
	}
	*col += len + 1;
}

// Key bits a touch at (px, py) stands for; *idx is the tapped list item, or -1.
static u32 tap_keys(int px, int py, int *idx)
{
	*idx = -1;
	for (int i = 0; i < nbtn; i++)
		if (px >= btns[i].x0 && px < btns[i].x1 && py >= btns[i].y0 && py < btns[i].y1) return btns[i].key;
	if (list_count) {
		int row = py / 8 + 1;
		if (row >= list_row0 && row < list_row0 + list_stride * list_count)
			*idx = list_first + (row - list_row0) / list_stride;
	}
	return 0;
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
	printf(" Capture    : %lu chunks / %lu bytes\n", (unsigned long)ncaps, (unsigned long)cap_bytes);
	printf(" Saving to  : %s\n", cur_dir[0] ? cur_dir : "(main folder)");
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
		int tap_idx = -1;
		if (kd & KEY_TOUCH) {
			touchPosition tp;
			hidTouchRead(&tp);
			kd |= tap_keys(tp.px, tp.py, &tap_idx);
		}
		if (kh & KEY_TOUCH) {          // holding a button down counts as holding its key (carrier test)
			touchPosition tp;
			int unused;
			hidTouchRead(&tp);
			kh |= tap_keys(tp.px, tp.py, &unused);
		}
		if (kd & KEY_START) break;

		// ---- input + bottom-screen content per screen
		if (tap_idx >= 0) {
			if (scr == S_MENU) { sel = tap_idx; kd |= KEY_A; }
			else if (scr == S_REPLAY && tap_idx < nnames) { fsel = tap_idx; del_pending = -1; kd |= KEY_A; }
			else if ((scr == S_NEC || scr == S_SIRC) && tap_idx < 2) { ((scr == S_NEC) ? &nec : &sirc)->field = tap_idx; }
		}
		switch (scr) {
		case S_MENU:
			if (kd & KEY_DOWN) sel = (sel + 1) % N_MENU;
			if (kd & KEY_UP)   sel = (sel + N_MENU - 1) % N_MENU;
			if (kd & KEY_A) {
				if (!ir_ok && sel != 5) { setstatus("IR service is not available."); break; }
				switch (sel) {
				case 0:
					if (recv_stuck) { setstatus("Recv is stuck, restart the app."); break; }
					learn_begin();
					if (lrn_active) { setstatus("Waiting for a button press..."); scr = S_LEARN; }
					break;
				case 6:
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
				if (kd & KEY_SELECT) {      // leave but keep this folder as the place new saves go to
					scr = S_MENU;
					setstatus("New saves go to: %s", cur_dir[0] ? cur_dir : "main folder");
					break;
				}
				if (kd & KEY_B) {
					if (cur_dir[0]) {       // up one level
						char back[44];
						snprintf(back, sizeof back, "%s/", cur_dir);
						cur_dir[0] = 0;
						nnames = list_lib(names, MAX_FILES); fsel = 0; del_pending = -1;
						for (int i = 0; i < nnames; i++) if (!strcmp(names[i], back)) fsel = i;
					} else scr = S_MENU;
					break;
				}
				if (kd & KEY_L) {           // new folder
					if (cur_dir[0]) setstatus("Folders can only be made in the main folder");
					else {
						char name[40], path[160], key[44];
						if (ask_name("New remote", name, sizeof name)) {
							make_path(path, sizeof path, name);
							if (mkdir(path, 0777) == 0) {
								setstatus("Created folder %s", name);
								nnames = list_lib(names, MAX_FILES); fsel = 0;
								snprintf(key, sizeof key, "%s/", name);
								for (int i = 0; i < nnames; i++) if (!strcmp(names[i], key)) fsel = i;
							} else setstatus("Could not create %s", name);
						}
					}
				}
				if (!nnames) break;
				if (kd & KEY_DOWN)  { fsel = (fsel + 1) % nnames; del_pending = -1; }
				if (kd & KEY_UP)    { fsel = (fsel + nnames - 1) % nnames; del_pending = -1; }
				if (kd & KEY_RIGHT) { fsel += LIB_PER; if (fsel >= nnames) fsel = nnames - 1; del_pending = -1; }
				if (kd & KEY_LEFT)  { fsel -= LIB_PER; if (fsel < 0) fsel = 0; del_pending = -1; }
				if (kd & KEY_A) {
					if (is_folder_entry(names[fsel])) {      // open a folder or go up
						if (!strcmp(names[fsel], "../")) cur_dir[0] = 0;
						else snprintf(cur_dir, sizeof cur_dir, "%.*s", (int)strlen(names[fsel]) - 1, names[fsel]);
						nnames = list_lib(names, MAX_FILES); fsel = 0; del_pending = -1;
						setstatus("%s - press Select to save new beams here", cur_dir[0] ? cur_dir : "Main folder");
						break;
					}
					Result r = 0;
					if (has_ext(names[fsel], ".irl")) {
						static u16 tl[MAX_MARKS * 2];
						int nl = load_learned(names[fsel], tl, MAX_MARKS * 2);
						if (!nl) { setstatus("Could not read %s", names[fsel]); break; }
						r = send_timings(tl, nl);
					} else if (has_ext(names[fsel], ".irk")) {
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
					if (!strcmp(names[fsel], "../")) setstatus("That can't be renamed");
					else {
						char base[NAME_LEN], extbuf[8], name[40], fn[NAME_LEN], oldp[160], newp[160];
						bool isdir = is_folder_entry(names[fsel]);
						snprintf(base, sizeof base, "%s", names[fsel]);
						if (isdir) { base[strlen(base) - 1] = 0; extbuf[0] = 0; }
						else {
							char *dot = strrchr(base, '.');
							snprintf(extbuf, sizeof extbuf, "%s", dot ? dot : "");
							if (dot) *dot = 0;
						}
						if (ask_name(base, name, sizeof name) && strcmp(name, base)) {
							if (isdir) {
								struct stat st;
								snprintf(fn, sizeof fn, "%s", name);
								snprintf(oldp, sizeof oldp, "%s/%s", CAP_DIR, base);
								snprintf(newp, sizeof newp, "%s/%s", CAP_DIR, fn);
								if (stat(newp, &st) == 0) { setstatus("%s already exists", fn); break; }
							} else {
								unique_file(name, extbuf, fn, sizeof fn);
								make_path(oldp, sizeof oldp, names[fsel]);
								make_path(newp, sizeof newp, fn);
							}
							if (rename(oldp, newp) == 0) setstatus("Renamed to %s", fn);
							else setstatus("Rename failed");
							nnames = list_lib(names, MAX_FILES);
							for (int i = 0; i < nnames; i++) {
								char shown[NAME_LEN];
								snprintf(shown, sizeof shown, "%s%s", fn, isdir ? "/" : "");
								if (!strcmp(names[i], shown)) fsel = i;
							}
						}
					}
				}
				if (kd & KEY_Y) {
					if (!strcmp(names[fsel], "../")) setstatus("Nothing to delete here");
					else if (del_pending != fsel) {
						del_pending = fsel;
						setstatus("Press Delete again to delete %s", names[fsel]);
					} else {
						char base[NAME_LEN], path[160];
						bool isdir = is_folder_entry(names[fsel]);
						snprintf(base, sizeof base, "%s", names[fsel]);
						if (isdir) base[strlen(base) - 1] = 0;
						make_path(path, sizeof path, base);
						int rc = isdir ? rmdir(path) : remove(path);
						if (rc == 0) setstatus("Deleted %s", base);
						else setstatus(isdir ? "Could not delete %s (is it empty?)" : "Could not delete %s", base);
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

					case S_LEARN:
				if (kd & KEY_B) { learn_end(); scr = S_MENU; break; }
				if (!lrn_active && lrn_done && !lrn_have) {
					lrn_nt = learn_timings(lrn_t, MAX_MARKS * 2);
					lrn_have = lrn_nt > 0;
					if (lrn_have) setstatus("Captured %d timings. A = test, Y = save", lrn_nt);
					else setstatus("Capture was empty. X = try again");
				}
				if (!lrn_active && lrn_err) { setstatus("Poll error %08lX", (unsigned long)lrn_err); lrn_err = 0; }
				if (kd & KEY_R) {
					learn_end(); lrn_rx = !lrn_rx; learn_begin();
					setstatus(lrn_rx ? "Background receive ON. Press a button." : "Background receive OFF. Press a button.");
				}
				if (kd & KEY_X) { learn_end(); learn_begin(); setstatus("Waiting for a button press..."); }
				if (lrn_have && (kd & KEY_A)) {
					Result r = send_timings(lrn_t, lrn_nt);
					if (R_SUCCEEDED(r)) setstatus("Sent the learned signal");
					else setstatus("Send failed: %08lX", (unsigned long)r);
				}
				if (lrn_have && (kd & KEY_Y)) {
					char def[40], name[40], fn[NAME_LEN], t[NAME_LEN];
					for (int i = 1; i < 1000; i++) {
						snprintf(def, sizeof def, "Learned %d", i);
						snprintf(t, sizeof t, "%s.irl", def);
						if (!file_exists(t)) break;
					}
					if (ask_name(def, name, sizeof name)) {
						if (save_learned(lrn_t, lrn_nt, name, fn, sizeof fn)) setstatus("Saved as %s", fn);
						else setstatus("Could not save to " CAP_DIR);
					}
				}
				break;
		case S_TEST:
			if (kd & KEY_B) { scr = S_MENU; break; }
			if (kd & KEY_X) { test_pat ^= 1; dirty = true; }
			if (kh & KEY_A) {
				static u8 burst[256];
				memset(burst, test_pat ? 0x00 : BURST_BYTE, sizeof burst);
				Result r = IRU_SetBitRate(g_rate);
				if (R_SUCCEEDED(r)) r = iruSendData(burst, sizeof burst, true);
				test_last = r; test_sent++;
					if (R_FAILED(r)) setstatus("Send failed: %08lX", (unsigned long)r);
					else if ((test_sent & 7) == 0) dirty = true;
			}
			break;

		case S_SETTINGS:
			if (kd & KEY_B) { scr = S_MENU; break; }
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
					}
				}
			}
			break;
		}

		// ---- draw (only when something changed: the console is single-buffered and tears otherwise)
		static u32 last_n = 0xFFFFFFFFu, last_b = 0xFFFFFFFFu;
		if (kd || last_n != ncaps || last_b != cap_bytes || (scr == S_LEARN && lrn_active && (++lrn_tick % 10) == 0)) dirty = true;
		last_n = ncaps; last_b = cap_bytes;
		if (!dirty) { gspWaitForVBlank(); continue; }
		dirty = false;
		gspWaitForVBlank();
		draw_top();
				consoleSelect(&botScr);
		consoleClear();
		nbtn = 0; list_count = 0;
		int col;
		switch (scr) {
		case S_MENU:
			printf("\x1b[1;1H MENU   (tap an item, or Up/Down + A)\n\n");
			for (int i = 0; i < N_MENU; i++) printf(" %c %s\n\n", i == sel ? '>' : ' ', menu_items[i]);
			list_row0 = 3; list_stride = 2; list_count = N_MENU; list_first = 0;
			break;
		case S_RECORD:
			printf("\x1b[1;1H RAW RECORDING\n\n");
			printf(" Point the remote at the 3DS IR window\n and press a button. Chunks appear\n here when bytes arrive.\n\n");
			printf(" Chunks: %lu   Bytes: %lu\n\n", (unsigned long)ncaps, (unsigned long)cap_bytes);
			if (ncaps) {
				u32 i = ncaps - 1; int n = cap_len[i] > 12 ? 12 : cap_len[i];
				printf(" Last chunk:\n ");
				hex_line(cap_data[i], n);
			}
			col = 1; btn(29, &col, "[Stop and save]", KEY_B);
			break;
		case S_REPLAY: {
			printf("\x1b[1;1H SAVED BEAMS  %.24s\n Tap a row to open or send it.\n\n", cur_dir[0] ? cur_dir : "(main folder)");
			if (!nnames) printf(" (nothing saved yet)\n");
			int first = (fsel / LIB_PER) * LIB_PER;
			for (int i = first; i < nnames && i < first + LIB_PER; i++) {
				char shown[NAME_LEN];
				const char *kind = "rec";
				snprintf(shown, sizeof shown, "%s", names[i]);
				if (is_folder_entry(shown)) {
					if (!strcmp(shown, "../")) { snprintf(shown, sizeof shown, "(up)"); kind = "back"; }
					else { shown[strlen(shown) - 1] = 0; kind = "folder"; }
				} else {
					char *dot = strrchr(shown, '.');
					if (dot) { kind = !strcmp(dot, ".irk") ? "code" : !strcmp(dot, ".irl") ? "learned" : "rec"; *dot = 0; }
				}
				printf(" %c %-24.24s %-7s\n\n", i == fsel ? '>' : ' ', shown, kind);
			}
			list_row0 = 4; list_stride = 2; list_first = first;
			list_count = nnames - first > LIB_PER ? LIB_PER : nnames - first;
			col = 1; btn(25, &col, "[< Page]", KEY_LEFT); btn(25, &col, "[Page >]", KEY_RIGHT);
			col = 1; btn(27, &col, "[Send]", KEY_A); btn(27, &col, "[Rename]", KEY_X);
			btn(27, &col, del_pending == fsel ? "[Confirm delete]" : "[Delete]", KEY_Y);
			col = 1; btn(29, &col, "[New folder]", KEY_L); btn(29, &col, "[Menu]", KEY_SELECT); btn(29, &col, "[Back]", KEY_B);
			break;
		}
		case S_NEC:
		case S_SIRC: {
			Code *c = (scr == S_NEC) ? &nec : &sirc;
			printf("\x1b[1;1H %s\n Tap Address or Command, then change it.\n\n", scr == S_NEC ? "NEC SENDER" : "SONY SIRC-12 SENDER");
			printf(" %c Address: %02X\n\n %c Command: %02X\n", c->field ? ' ' : '>', c->addr, c->field ? '>' : ' ', c->cmd);
			list_row0 = 4; list_stride = 2; list_count = 2; list_first = 0;
			col = 1; btn(13, &col, "[-1]", KEY_DOWN); btn(13, &col, "[+1]", KEY_UP);
			btn(13, &col, "[-16]", KEY_L); btn(13, &col, "[+16]", KEY_R);
			col = 1; btn(27, &col, "[Send]", KEY_A); btn(27, &col, "[Save as...]", KEY_Y);
			col = 1; btn(29, &col, "[Back]", KEY_B);
			break;
		}
		case S_LEARN:
			printf("\x1b[1;1H LEARN A REMOTE\n\n");
			if (lrn_active) {
				printf(" Hold the remote close to the 3DS\n top-edge IR window and press ONE\n button.\n\n");
				printf(" Polls: %lu  Hits: %lu  Marks: %lu\n\n", (unsigned long)lrn_polls, (unsigned long)lrn_hits, (unsigned long)lrn_n);
				printf(" Background receive: %s\n", lrn_rx ? "ON" : "off");
				col = 1; btn(27, &col, "[Restart]", KEY_X); btn(27, &col, "[Toggle receive]", KEY_R);
			} else if (lrn_have) {
				printf(" Captured %d timings (%lu marks)\n First: ", lrn_nt, (unsigned long)lrn_n);
				for (int i = 0; i < lrn_nt && i < 6; i++) printf("%u ", lrn_t[i]);
				printf("\n");
				col = 1; btn(27, &col, "[Send test]", KEY_A); btn(27, &col, "[Save as...]", KEY_Y); btn(27, &col, "[Again]", KEY_X);
			} else {
				printf(" Nothing captured.\n");
				col = 1; btn(27, &col, "[Try again]", KEY_X);
			}
			col = 1; btn(29, &col, "[Back]", KEY_B);
			break;
		case S_TEST:
			printf("\x1b[1;1H CARRIER TEST   (hold the button)\n\n");
			printf(" Pattern: %s\n", test_pat ? "solid pulses (brightest)" : "36 kHz carrier");
			printf(" Sent: %lu   Last result: %08lX\n\n", (unsigned long)test_sent, (unsigned long)test_last);
			printf(" The LED is invisible, but a phone\n camera shows it as a purple glow.\n");
			col = 1; btn(20, &col, "[ HOLD TO SEND ]", KEY_A);
			col = 1; btn(25, &col, "[Switch pattern]", KEY_X);
			col = 1; btn(29, &col, "[Back]", KEY_B);
			break;
		case S_SETTINGS:
			printf("\x1b[1;1H SETTINGS\n\n");
			printf(" %c Bit-rate value : %u\n", '>', g_rate);
			printf("\n Values 3-9 = 115200, 96000, 72000,\n 48000, 36000, 24000, 18000 baud.\n Carrier = baud / 2, so value 5 gives\n 36 kHz (closest to 38 kHz remotes).\n");
			col = 1; btn(13, &col, "[-]", KEY_LEFT); btn(13, &col, "[+]", KEY_RIGHT);
			col = 1; btn(29, &col, "[Back]", KEY_B);
			break;
		}
		gfxFlushBuffers();
		gfxSwapBuffers();
		gspWaitForVBlank();
	}

	// A recv that is still blocked in the service would hang iruExit, so only close cleanly if idle.
	if (rec_run) rec_run = false;
	learn_end();
	if (!rec_active && !lrn_active && ir_ok) iruExit();
	gfxExit();
	return 0;
}
