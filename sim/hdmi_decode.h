// HDMI sink model shared by the simulations: TMDS/TERC4 decode, packet ECC,
// ACR, audio samples, video check.
#pragma once
#include <cstdint>
#include <cstdio>
#include <vector>

struct Hdmi {
	int terc4[1024]; int ctrl[1024];
	enum { NONE, VGUARD, DGUARD, TERC, CTRL, VIDEO } last = NONE;
	int run = 0;                 // TERC4 cycles in the current island
	int pre_run = 0;             // consecutive data-island preamble cycles
	bool in_island = false;
	uint32_t hdr = 0; uint64_t sub[4] = {0,0,0,0};
	uint64_t packets = 0, bad_ecc = 0, bad_structure = 0, types[256] = {0};
	uint32_t acr_n = 0, acr_cts = 0;
	std::vector<int16_t> left;   // decoded audio samples (L)
	uint64_t video_pixels = 0, video_mismatch = 0, first_mm = 0, last_mm = 0;
	uint32_t rgb_hist[4] = {0,0,0,0}; int de_hist[4] = {0,0,0,0};
	int vline = 0, vcol = 0, vs_prev = 0, de_prev2 = 0;
	Hdmi() {
		static const char *t[16] = {"1010011100","1001100011","1011100100","1011100010","0101110001","0100011110",
			"0110001110","0100111100","1011001100","0100111001","0110011100","1011000110","1010001110","1001110001",
			"0101100011","1011000011"};
		for (int i = 0; i < 1024; i++) terc4[i] = -1, ctrl[i] = -1;
		for (int k = 0; k < 16; k++) { int v = 0; for (int b = 0; b < 10; b++) v = (v << 1) | (t[k][b] - '0'); terc4[v] = k; }
		ctrl[0b1101010100] = 0; ctrl[0b0010101011] = 1; ctrl[0b0101010100] = 2; ctrl[0b1010101011] = 3;
	}
	static uint8_t ecc8(const uint8_t *bits, int n) {
		uint8_t e = 0;
		for (int i = 0; i < n; i++) e = (e >> 1) ^ (((e ^ bits[i]) & 1) ? 0x83 : 0);
		return e;
	}
	static int tmds_decode(int q) {
		int d = q & 0xFF; if (q & 0x200) d ^= 0xFF;
		int out = d & 1;
		for (int i = 1; i < 8; i++) {
			int b = ((d >> i) ^ (d >> (i - 1))) & 1;
			if (!(q & 0x100)) b ^= 1;
			out |= b << i;
		}
		return out;
	}
	void finish_packet() {
		packets++;
		uint8_t hb[24], hp = (hdr >> 24) & 0xFF;
		for (int i = 0; i < 24; i++) hb[i] = (hdr >> i) & 1;
		if (ecc8(hb, 24) != hp) bad_ecc++;
		for (int k = 0; k < 4; k++) {
			uint8_t sb[56]; for (int i = 0; i < 56; i++) sb[i] = (sub[k] >> i) & 1;
			if (ecc8(sb, 56) != ((sub[k] >> 56) & 0xFF)) bad_ecc++;
		}
		uint8_t type = hdr & 0xFF;
		types[type]++;
		if (type == 0x01) {
			uint64_t s = sub[0];
			acr_cts = (((s >> 8) & 0x0F) << 16) | (((s >> 16) & 0xFF) << 8) | ((s >> 24) & 0xFF);
			acr_n   = (((s >> 32) & 0x0F) << 16) | (((s >> 40) & 0xFF) << 8) | ((s >> 48) & 0xFF);
		}
		if (type == 0x02) {
			uint8_t present = (hdr >> 8) & 0x0F;
			for (int k = 0; k < 4; k++) if (present & (1 << k)) left.push_back((int16_t)((sub[k] >> 8) & 0xFFFF));
		}
	}
	void tick(int q0, int q1, int q2, uint32_t rgb_in, bool de_in, bool vs_in = false) {
		if (vs_in && !vs_prev) vline = 0;
		vs_prev = vs_in;
		if (de_in) vcol++;
		if (!de_in && de_prev2) { vline++; vcol = 0; }
		de_prev2 = de_in;
		// sink-side view of the expected pixel (hdmi_tx delays video and DE by 3 clocks)
		rgb_hist[3] = rgb_hist[2]; rgb_hist[2] = rgb_hist[1]; rgb_hist[1] = rgb_hist[0]; rgb_hist[0] = rgb_in;
		de_hist[3] = de_hist[2]; de_hist[2] = de_hist[1]; de_hist[1] = de_hist[0]; de_hist[0] = de_in;

		bool vguard = q0 == 0b1011001100 && q1 == 0b0100110011 && q2 == 0b1011001100;
		bool dguard = q1 == 0b0100110011 && q2 == 0b0100110011 && terc4[q0] >= 0;
		bool terc   = terc4[q0] >= 0 && terc4[q1] >= 0 && terc4[q2] >= 0 && !dguard;
		bool isctrl = ctrl[q0] >= 0 && ctrl[q1] >= 0 && ctrl[q2] >= 0;

		if (isctrl) {
			// data island preamble: CTL0..3 = 1,0,1,0 -> ch1 = 01, ch2 = 01
			if (ctrl[q1] == 1 && ctrl[q2] == 1) pre_run++; else pre_run = 0;
			if (in_island) { bad_structure++; in_island = false; }
			last = CTRL; return;
		}
		if (dguard) {
			// guard bands are 2 cycles: leading (after the preamble) or trailing (after packets)
			if (!in_island && last == CTRL) {
				if (pre_run != 8) bad_structure++;
				in_island = true; run = 0;
			}
			else if (in_island && run > 0) {
				if (run % 32) bad_structure++;
				in_island = false;
			}
			pre_run = 0; last = DGUARD; return;
		}
		if (terc && in_island) {
			int c = run % 32;
			if (c == 0) { hdr = 0; for (int k = 0; k < 4; k++) sub[k] = 0; }
			int d0 = terc4[q0], d1 = terc4[q1], d2 = terc4[q2];
			// CH0 D3 is the packet start flag: 0 on the first clock of a packet, 1 after (HDMI 1.4 5.2.3.1)
			if (((d0 >> 3) & 1) != (c != 0)) bad_structure++;
			hdr |= (uint32_t)((d0 >> 2) & 1) << c;
			for (int k = 0; k < 4; k++) {
				sub[k] |= (uint64_t)((d1 >> k) & 1) << (2 * c);
				sub[k] |= (uint64_t)((d2 >> k) & 1) << (2 * c + 1);
			}
			if (c == 31) finish_packet();
			run++; last = TERC; return;
		}
		if (vguard) { last = VGUARD; pre_run = 0; return; }
		// video period
		if (de_hist[3]) {
			video_pixels++;
			uint32_t got = (tmds_decode(q2) << 16) | (tmds_decode(q1) << 8) | tmds_decode(q0);
			// the first frame after reset is ignored (the transmitter is still learning the timing)
			if (got != rgb_hist[3] && video_pixels > 600000) { if (!video_mismatch) first_mm = video_pixels; last_mm = video_pixels; video_mismatch++;
				if (video_mismatch < 10) printf("[tb] mismatch at line %d col %d: got %06X expected %06X\n", vline, vcol, got, rgb_hist[3]); }
		}
		last = VIDEO; pre_run = 0;
	}
};
