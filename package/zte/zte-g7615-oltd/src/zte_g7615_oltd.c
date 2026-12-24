// SPDX-License-Identifier: GPL-2.0-only
/*
 * Native G7615 V1 external-FPGA GPON OLT daemon.
 *
 * Replaces the 32-bit vendor xpondrv on ZTE G7615 V1 (ZX279132 + external
 * Xilinx FPGA).  It owns the FPGA PON-MAC registers through the native
 * /dev/peripheral ABI, drives one standard GPON ONU through discovery,
 * ranging, PLOAM configuration and baseline OMCI provisioning, and keeps
 * the downstream 1490 nm TX gate off until the daemon is ready and under
 * the kernel laser lease.
 */
#define _DEFAULT_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <net/if.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "g7615_hal.h"
#include "zte_fttrd.h"

#define G7615_ONU_ID		1U
#define G7615_OMCI_GEM		0x0001U
#define G7615_DATA_GEM		0x0100U
#define G7615_DATA_ALLOC	0x0100U

#define LEASE_SYSFS	"/sys/bus/spi/devices/spi0.0/tx_lease_ms"
#define LEASE_STATE_SYSFS "/sys/bus/spi/devices/spi0.0/tx_lease_state"
#define LEASE_MS	5000
#define LEASE_FEED_MS	1000

static volatile sig_atomic_t g_stop;
static struct fttr_ctx g_ctx;

static void on_signal(int sig)
{
	(void)sig;
	g_stop = 1;
}

static int64_t mono_ms(void)
{
	struct timespec ts;

	if (clock_gettime(CLOCK_MONOTONIC, &ts) < 0)
		return 0;
	return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int write_text(const char *path, const char *text)
{
	int fd = open(path, O_WRONLY | O_CLOEXEC);

	if (fd < 0)
		return -errno;
	ssize_t n = write(fd, text, strlen(text));
	int err = errno;
	close(fd);
	if (n != (ssize_t)strlen(text))
		return -(n < 0 ? err : EIO);
	return 0;
}

static int lease_feed(void)
{
	char buf[32];
	int n = snprintf(buf, sizeof(buf), "%d\n", LEASE_MS);

	if (n <= 0)
		return -EINVAL;
	return write_text(LEASE_SYSFS, buf);
}

static void lease_disarm(void)
{
	(void)write_text(LEASE_SYSFS, "0\n");
}

static int lease_expiries_read(unsigned int *out)
{
	char buf[128];
	char *p, *end;
	ssize_t n;
	int fd = open(LEASE_STATE_SYSFS, O_RDONLY | O_CLOEXEC);

	if (fd < 0)
		return -errno;
	n = read(fd, buf, sizeof(buf) - 1);
	close(fd);
	if (n <= 0)
		return n < 0 ? -errno : -EIO;
	buf[n] = '\0';
	p = strstr(buf, "expiries=");
	if (!p)
		return -ENOENT;
	p += strlen("expiries=");
	errno = 0;
	unsigned long v = strtoul(p, &end, 10);

	if (errno || end == p)
		return -EINVAL;
	*out = (unsigned int)v;
	return 0;
}

static int if_up(const char *name)
{
	struct ifreq ifr;
	int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
	int rc;

	if (fd < 0)
		return -errno;
	memset(&ifr, 0, sizeof(ifr));
	strncpy(ifr.ifr_name, name, IFNAMSIZ - 1);
	rc = ioctl(fd, SIOCGIFFLAGS, &ifr);
	if (rc == 0) {
		ifr.ifr_flags |= IFF_UP;
		rc = ioctl(fd, SIOCSIFFLAGS, &ifr);
	}
	if (rc < 0)
		rc = -errno;
	else
		rc = 0;
	close(fd);
	return rc;
}

/* ---- OMCI glue required by the reused baseline OMCI engine ---- */

void zx201_olt_open_service(struct fttr_ctx *ctx, struct fttr_onu *o)
{
	if (!fttr_onu_service_open(ctx, o)) {
		fprintf(stderr, "zte-g7615-oltd: onu=%u service open refused (auth_state=%u)\n",
			o->onu_id, o->auth_state);
		return;
	}
	(void)omci_olt_provision_onu(ctx, o);
}

/* ---- PLOAM helpers ---- */

static uint32_t calc_eqd(uint32_t info3, uint32_t info4)
{
	uint32_t exp_frm = info3 & 0x0fU;
	uint32_t act_frm = (info3 >> 4) & 0x0fU;
	uint32_t bit_shift = (info3 >> 13) & 0x07U;
	uint32_t exp_start = (info4 >> 16) & 0xffffU;
	uint32_t act_start = info4 & 0xffffU;
	int64_t eqd;

	if (act_frm < exp_frm)
		act_frm += 16U;
	exp_frm += 2U; /* FTTR_TEQD_FRAMES */
	eqd = ((int64_t)exp_frm - (int64_t)act_frm) * 19440LL * 8LL +
	      ((int64_t)exp_start - (int64_t)act_start) * 8LL - (int64_t)bit_shift;
	return eqd > 0 ? (uint32_t)eqd : 0U;
}

static void format_sn(const uint8_t raw[8], char out[17])
{
	static const char hex[] = "0123456789abcdef";
	unsigned int i;

	for (i = 0; i < 4; i++)
		out[i] = (raw[i] >= 0x20 && raw[i] <= 0x7e) ? (char)raw[i] : '?';
	for (i = 0; i < 4; i++) {
		out[4 + i * 2] = hex[(raw[4 + i] >> 4) & 0xf];
		out[4 + i * 2 + 1] = hex[raw[4 + i] & 0xf];
	}
	out[12] = 0;
}

static int send_sn_broadcast(void)
{
	static const uint8_t overhead[10] = {
		0x20, 0x00, 0x00, 0xaa, 0xab, 0x59, 0x83, 0x20, 0x00, 0x00,
	};
	static const uint8_t ext_burst[10] = {
		0x77, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	};
	int rc;

	rc = g7615_hal_ploam_send(g_ctx.periph_fd, 0xffU, 0x01U, overhead, 3);
	if (rc)
		return rc;
	return g7615_hal_ploam_send(g_ctx.periph_fd, 0xffU, 0x14U,
				    ext_burst, 3);
}

struct cfg_step {
	uint8_t type;
	uint8_t payload[10];
	const char *name;
};

static const struct cfg_step cfg_steps[] = {
	{ 0x0e, { 0x01, 0x00, 0x10, 0, 0, 0, 0, 0, 0, 0 },
	  "Configure_Port_ID(OMCI=0x001)" },
	{ 0x08, { 0x02, 0x00, 0x10, 0, 0, 0, 0, 0, 0, 0 },
	  "Encrypted_Port_ID(0x001)" },
	{ 0x12, { 0x00, 0x00, 0x9c, 0x40, 0, 0, 0, 0, 0, 0 },
	  "BER_Interval(40000)" },
	{ 0x08, { 0x02, 0x10, 0x00, 0, 0, 0, 0, 0, 0, 0 },
	  "Encrypted_Port_ID(0x100)" },
	{ 0x0a, { 0x00, 0x10, 0x01, 0, 0, 0, 0, 0, 0, 0 },
	  "Assign_Alloc_ID(0x001)" },
	{ 0x0a, { 0x10, 0x00, 0x01, 0, 0, 0, 0, 0, 0, 0 },
	  "Assign_Alloc_ID(0x100)" },
};

enum daemon_state {
	ST_WAIT_SN = 0,
	ST_WAIT_RANGE,
	ST_WAIT_PW,
	ST_CFG_WAIT_ACK,
	ST_OMCI,
};

static enum daemon_state g_state = ST_WAIT_SN;
static uint8_t g_sn[8];
static bool g_have_sn;
static int g_pw_count;
static uint8_t g_pw[10];
static unsigned int g_cfg_idx;
static unsigned int g_cfg_retries;
static int64_t g_next_bcast_ms;
static int64_t g_next_window_ms;
static int64_t g_next_cfg_ms;
static int64_t g_state_deadline_ms;
static int64_t g_next_assign_ms;
static int64_t g_omci_retry_ms;

static void send_assign_onu_id(uint8_t onu_id)
{
	uint8_t pl[10] = { 0 };

	pl[0] = onu_id;
	memcpy(&pl[1], g_sn, 8);
	pl[9] = 0x00;
	(void)g7615_hal_ploam_send(g_ctx.periph_fd, 0xffU, 0x03U, pl, 3);
}

static void send_ack_step(void)
{
	const struct cfg_step *s = &cfg_steps[g_cfg_idx];

	(void)g7615_hal_ploam_send(g_ctx.periph_fd, G7615_ONU_ID, s->type,
				   s->payload, 3);
	g_next_cfg_ms = mono_ms() + 1000;
	g_cfg_retries = 0;
}

static void send_password_request(void)
{
	static const uint8_t none[10] = { 0 };

	/* Vendor oracle sends Request_Password with times=1 (ctl=0x3). */
	(void)g7615_hal_ploam_send(g_ctx.periph_fd, G7615_ONU_ID, 0x09U,
				   none, 1);
}

static void start_omci(void)
{
	struct fttr_onu *o = &g_ctx.onus[G7615_ONU_ID];
	char sn[17];
	int rc;

	memset(o, 0, sizeof(*o));
	o->present = true;
	o->whitelisted = true;
	o->online = true;
	o->onu_id = (uint8_t)G7615_ONU_ID;
	o->omci_gem = G7615_OMCI_GEM;
	o->data_gem = G7615_DATA_GEM;
	o->alloc_id = G7615_DATA_ALLOC;
	memcpy(o->raw_sn, g_sn, 8);
	format_sn(g_sn, sn);
	snprintf(o->sn, sizeof(o->sn), "%s", sn);
	snprintf(o->alias, sizeof(o->alias), "FTTR-ONU-%u", G7615_ONU_ID);
	snprintf(o->model, sizeof(o->model), "RTL9601D/GPON");
	o->state = ONU_STATE_O5_OPERATION;
	o->last_seen_mono = fttr_mono_sec();
	fttr_onu_auth_reset(&g_ctx, o);
	rc = omci_olt_provision_onu(&g_ctx, o);
	if (rc) {
		fprintf(stderr, "zte-g7615-oltd: provision_onu failed: %s\n",
			strerror(-rc));
		g_omci_retry_ms = mono_ms() + 2000;
	} else {
		fprintf(stderr, "zte-g7615-oltd: ONU-%u SN=%s O5, OMCI provisioning started\n",
			G7615_ONU_ID, o->sn);
		g_omci_retry_ms = 0;
	}
	g_next_bcast_ms = mono_ms() + 10000;
	g_next_window_ms = g_next_bcast_ms;
	g_state = ST_OMCI;
}

static int setup_data_path(void)
{
	int rc;

	rc = g7615_hal_stage_data(g_ctx.periph_fd, G7615_ONU_ID,
				  G7615_DATA_ALLOC, G7615_DATA_GEM, 2U, 1U);
	if (rc) {
		fprintf(stderr, "zte-g7615-oltd: data table setup failed: %s\n",
			strerror(-rc));
		return rc;
	}
	fprintf(stderr, "zte-g7615-oltd: DBA/GEM tables staged: onu=%u alloc=0x%x data_gem=0x%x\n",
		G7615_ONU_ID, G7615_DATA_ALLOC, G7615_DATA_GEM);
	return 0;
}

static void enter_wait_sn(void)
{
	g_state = ST_WAIT_SN;
	g_have_sn = false;
	g_pw_count = 0;
	g_cfg_idx = 0;
	g_cfg_retries = 0;
	g_next_bcast_ms = 0;
	g_next_window_ms = 0;
	g_state_deadline_ms = mono_ms() + 60000;
}

/*
 * The kernel already forced dtx_tx_cfg off when its TX lease expired (e.g.
 * while this process was stopped or descheduled).  Re-arm first, then bring
 * the PON MAC and discovery back up from a clean table state.
 */
static int recover_after_lease_expiry(void)
{
	int rc;

	rc = g7615_hal_tx_off(g_ctx.periph_fd);
	if (rc)
		return rc;
	rc = g7615_hal_hw_init(g_ctx.periph_fd);
	if (rc)
		return rc;
	omci_olt_onu_forget(&g_ctx.onus[G7615_ONU_ID]);
	rc = lease_feed();
	if (rc)
		return rc;
	rc = g7615_hal_tx_on(g_ctx.periph_fd);
	if (rc)
		return rc;
	enter_wait_sn();
	return 0;
}

static void handle_upstream(uint8_t onu_id, uint8_t msg_id,
			    const uint8_t data[10], uint32_t info3,
			    uint32_t info4)
{
	int64_t now = mono_ms();

	switch (g_state) {
	case ST_WAIT_SN:
		if (msg_id == 0x01U && (info3 & (1U << 10U))) {
			/* Serial_Number from an unregistered ONU (O2/O3). */
			memcpy(g_sn, data, 8);
			g_have_sn = true;
			char sn[17];
			format_sn(g_sn, sn);
			fprintf(stderr,
				"zte-g7615-oltd: SN response onu=0x%02x SN=%s, assigning ONU-ID %u\n",
				onu_id, sn, G7615_ONU_ID);
			(void)g7615_hal_enable_tcont(g_ctx.periph_fd,
						     G7615_ONU_ID,
						     G7615_ONU_ID, true);
			send_assign_onu_id(G7615_ONU_ID);
			g_state = ST_WAIT_RANGE;
			g_next_window_ms = now + 20;
			g_next_assign_ms = now + 1000;
			g_state_deadline_ms = now + 12000;
		}
		break;
	case ST_WAIT_RANGE:
		if (msg_id == 0x01U && (info3 & (1U << 8U)) &&
		    (onu_id == G7615_ONU_ID || onu_id == 0xffU) &&
		    !memcmp(data, g_sn, 8)) {
			uint32_t eqd = calc_eqd(info3, info4);
			uint8_t pl[10] = { 0 };

			pl[0] = 0x00;
			pl[1] = (uint8_t)(eqd >> 24);
			pl[2] = (uint8_t)(eqd >> 16);
			pl[3] = (uint8_t)(eqd >> 8);
			pl[4] = (uint8_t)eqd;
			fprintf(stderr,
				"zte-g7615-oltd: ranging response i3=0x%08x i4=0x%08x EqD=%u (0x%x)\n",
				info3, info4, eqd, eqd);
			(void)g7615_hal_ploam_send(g_ctx.periph_fd,
						   G7615_ONU_ID, 0x04U, pl, 3);
			(void)g7615_hal_stage_omcc(g_ctx.periph_fd,
						   (uint8_t)G7615_ONU_ID);
			usleep(1000);
			g_pw_count = 0;
			memset(g_pw, 0, sizeof(g_pw));
			send_password_request();
			g_state = ST_WAIT_PW;
			g_state_deadline_ms = now + 5100;
			fprintf(stderr,
				"zte-g7615-oltd: ONU-%u O5, Request_Password sent\n",
				G7615_ONU_ID);
		}
		break;
	case ST_WAIT_PW:
		if (msg_id == 0x02U && onu_id == G7615_ONU_ID) {
			if (g_pw_count == 0) {
				memcpy(g_pw, data, 10);
				g_pw_count = 1;
			} else if (!memcmp(g_pw, data, 10)) {
				g_pw_count++;
			} else {
				g_pw_count = 0;
			}
			if (g_pw_count >= 3) {
				fprintf(stderr,
					"zte-g7615-oltd: password authentication OK (3 identical PLOAMu)\n");
				g_cfg_idx = 0;
				g_cfg_retries = 0;
				g_state = ST_CFG_WAIT_ACK;
				send_ack_step();
			}
		}
		break;
	case ST_CFG_WAIT_ACK:
		if (msg_id == 0x09U && onu_id == G7615_ONU_ID) {
			const struct cfg_step *s = &cfg_steps[g_cfg_idx];
			uint8_t expect[10];

			expect[0] = s->type;
			expect[1] = 0x01;
			expect[2] = s->type;
			memcpy(&expect[3], s->payload, 6);
			expect[9] = 0;
			if (!memcmp(data, expect, 10)) {
				fprintf(stderr,
					"zte-g7615-oltd: ACK %s (step %u/%zu)\n",
					s->name, g_cfg_idx + 1,
					sizeof(cfg_steps) / sizeof(cfg_steps[0]));
				g_cfg_idx++;
				if (g_cfg_idx >=
				    sizeof(cfg_steps) / sizeof(cfg_steps[0])) {
					if (setup_data_path() == 0)
						start_omci();
					else
						enter_wait_sn();
				} else {
					g_cfg_retries = 0;
					send_ack_step();
				}
			}
		}
		break;
	case ST_OMCI:
		/* Late duplicate PLOAMs (ACKs / keepalive 0x08) are drained. */
		if (msg_id == 0x01U && (info3 & (1U << 10U)) &&
		    onu_id == 0xffU) {
			/* ONU rebooted / re-registering: restart discovery. */
			fprintf(stderr,
				"zte-g7615-oltd: ONU re-registering (SN response), restarting discovery\n");
			omci_olt_onu_forget(&g_ctx.onus[G7615_ONU_ID]);
			enter_wait_sn();
			handle_upstream(onu_id, msg_id, data, info3, info4);
		}
		break;
	}
}

static void drain_ploam(void)
{
	int n;

	for (n = 0; n < 256; n++) {
		uint8_t onu_id = 0, msg_id = 0, data[10];
		uint32_t i3 = 0, i4 = 0;
		int rc = g7615_hal_ploam_recv(g_ctx.periph_fd, &onu_id,
					     &msg_id, data, &i3, &i4);

		if (rc == 0)
			break;
		if (rc == -EBADMSG)
			continue;
		if (rc < 0) {
			fprintf(stderr, "zte-g7615-oltd: PLOAM RX error: %s\n",
				strerror(-rc));
			break;
		}
		handle_upstream(onu_id, msg_id, data, i3, i4);
	}
}

static void tick_state(void)
{
	int64_t now = mono_ms();

	switch (g_state) {
	case ST_WAIT_SN:
		if (now >= g_next_bcast_ms) {
			int rc = send_sn_broadcast();

			if (rc)
				fprintf(stderr, "zte-g7615-oltd: SN request send failed: %s\n",
					strerror(-rc));
			g_next_bcast_ms = now + 1000;
			if (g_next_window_ms < now + 50)
				g_next_window_ms = now + 50;
		}
		if (now >= g_next_window_ms) {
			int rc = g7615_hal_sn_window(g_ctx.periph_fd, false);

			if (rc && rc != -EBUSY)
				fprintf(stderr, "zte-g7615-oltd: SN window failed: %s\n",
					strerror(-rc));
			g_next_window_ms = now + 200;
		}
		break;
	case ST_WAIT_RANGE:
		if (now >= g_next_window_ms) {
			(void)g7615_hal_sn_window(g_ctx.periph_fd, true);
			g_next_window_ms = now + 100;
		}
		if (now >= g_next_assign_ms && g_have_sn) {
			send_assign_onu_id(G7615_ONU_ID);
			g_next_assign_ms = now + 2000;
		}
		break;
	case ST_CFG_WAIT_ACK:
		if (now >= g_next_cfg_ms) {
			if (g_cfg_retries < 3) {
				g_cfg_retries++;
				fprintf(stderr, "zte-g7615-oltd: retry PLOAM step %u (%s)\n",
					g_cfg_idx, cfg_steps[g_cfg_idx].name);
				(void)g7615_hal_ploam_send(g_ctx.periph_fd,
							   G7615_ONU_ID,
							   cfg_steps[g_cfg_idx].type,
							   cfg_steps[g_cfg_idx].payload,
							   3);
				g_next_cfg_ms = now + 1000;
			} else {
				fprintf(stderr, "zte-g7615-oltd: PLOAM config timeout at %s, restart discovery\n",
					cfg_steps[g_cfg_idx].name);
				enter_wait_sn();
			}
		}
		break;
	case ST_OMCI:
		/*
		 * Keep the standard discovery window alive in O5 like the
		 * vendor stack, so a rebooted/reconnected ONU can respond
		 * with its serial number and be re-registered.
		 */
		if (now >= g_next_bcast_ms) {
			int rc = send_sn_broadcast();

			if (rc)
				fprintf(stderr,
					"zte-g7615-oltd: periodic SN request failed: %s\n",
					strerror(-rc));
			g_next_bcast_ms = now + 10000;
			g_next_window_ms = now + 100;
		}
		if (now >= g_next_window_ms) {
			int rc = g7615_hal_sn_window(g_ctx.periph_fd, false);

			if (rc && rc != -EBUSY)
				fprintf(stderr,
					"zte-g7615-oltd: periodic SN window failed: %s\n",
					strerror(-rc));
			g_next_window_ms = g_next_bcast_ms + 100;
		}
		break;
	default:
		break;
	}

	if ((g_state == ST_WAIT_PW || g_state == ST_WAIT_RANGE ||
	     g_state == ST_WAIT_SN) && g_state_deadline_ms &&
	    now >= g_state_deadline_ms) {
		fprintf(stderr, "zte-g7615-oltd: state %d timeout, restarting discovery\n",
			g_state);
		enter_wait_sn();
	}
}

static void tick_omci(void)
{
	struct fttr_onu *o = &g_ctx.onus[G7615_ONU_ID];
	int64_t now;

	if (g_ctx.omci_sock < 0)
		return;
	omci_olt_handle_rx(&g_ctx);
	if (g_state != ST_OMCI)
		return;
	(void)omci_olt_provision_tick(&g_ctx);
	now = mono_ms();
	if (o->present && o->state == ONU_STATE_OMCI_SYNCED) {
		g_omci_retry_ms = 0;
		return;
	}
	if (o->present && o->prov_phase == 0U) {
		if (!g_omci_retry_ms)
			g_omci_retry_ms = now + 3000;
		else if (now >= g_omci_retry_ms) {
			fprintf(stderr, "zte-g7615-oltd: retrying OMCI provisioning\n");
			if (omci_olt_provision_onu(&g_ctx, o) == 0)
				g_omci_retry_ms = 0;
			else
				g_omci_retry_ms = now + 3000;
		}
	}
}

static void stop_laser(void)
{
	int rc = g7615_hal_tx_off(g_ctx.periph_fd);

	if (rc) {
		/*
		 * Do not disarm the kernel lease on a failed TX-off: keep it
		 * armed so expiry still forces dtx_tx_cfg off.
		 */
		fprintf(stderr,
			"zte-g7615-oltd: TX OFF failed: %s (keeping TX lease armed)\n",
			strerror(-rc));
		return;
	}
	fprintf(stderr, "zte-g7615-oltd: TX gate off\n");
	lease_disarm();
}

int main(int argc, char **argv)
{
	int fd;
	int rc;
	int64_t next_lease_ms = 0;
	unsigned int lease_expiries_seen = 0;

	(void)argc;
	(void)argv;
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	signal(SIGPIPE, SIG_IGN);

	fd = g7615_hal_open();
	if (fd < 0) {
		fprintf(stderr, "zte-g7615-oltd: open %s failed: %s\n",
			G7615_PERIPH_PATH, strerror(-fd));
		return 1;
	}

	memset(&g_ctx, 0, sizeof(g_ctx));
	g_ctx.periph_fd = fd;
	g_ctx.omci_sock = -1;
	g_ctx.cfg.loid_mode = FTTR_LOID_LEGACY;
	g_ctx.cfg.mgmt_enabled = false;
	g_ctx.cfg.mgmt_vid = 0;
	g_ctx.cfg.auto_auth = true;
	g_ctx.cfg.onu_optical_fix = true;

	fprintf(stderr, "zte-g7615-oltd: starting G7615 V1 native FPGA PON OLT\n");
	if (g7615_hal_tx_off(fd))
		fprintf(stderr, "zte-g7615-oltd: initial TX off failed\n");

	rc = g7615_hal_hw_init(fd);
	if (rc) {
		fprintf(stderr, "zte-g7615-oltd: FPGA PON init failed: %s\n",
			strerror(-rc));
		stop_laser();
		g7615_hal_close(fd);
		return 1;
	}
	fprintf(stderr, "zte-g7615-oltd: FPGA PON MAC initialized, TX gate off\n");

	(void)if_up("mini-olt");
	(void)if_up("fttr0");

	rc = omci_olt_open(&g_ctx);
	if (rc < 0) {
		fprintf(stderr, "zte-g7615-oltd: omci_olt_open failed: %s\n",
			strerror(-rc));
		stop_laser();
		g7615_hal_close(fd);
		return 1;
	}
	fprintf(stderr, "zte-g7615-oltd: mini-olt AF_PACKET OMCI socket ready (ifindex=%d)\n",
		g_ctx.omci_ifindex);

	/* Arm kernel lease before lighting the laser; fail-safe is kernel-side. */
	rc = lease_feed();
	if (rc) {
		fprintf(stderr, "zte-g7615-oltd: kernel TX lease unavailable: %s\n",
			strerror(-rc));
		stop_laser();
		omci_olt_close(&g_ctx);
		g7615_hal_close(fd);
		return 1;
	}
	if (lease_expiries_read(&lease_expiries_seen) < 0)
		lease_expiries_seen = 0;
	next_lease_ms = mono_ms() + LEASE_FEED_MS;

	rc = g7615_hal_tx_on(fd);
	if (rc) {
		fprintf(stderr, "zte-g7615-oltd: TX gate on failed: %s\n",
			strerror(-rc));
		stop_laser();
		omci_olt_close(&g_ctx);
		g7615_hal_close(fd);
		return 1;
	}
	fprintf(stderr, "zte-g7615-oltd: TX gate on, discovery active\n");
	enter_wait_sn();

	while (!g_stop) {
		int64_t now = mono_ms();

		drain_ploam();
		tick_state();
		tick_omci();

		now = mono_ms();
		if (now >= next_lease_ms) {
			unsigned int expiries = 0;

			if (lease_expiries_read(&expiries) == 0 &&
			    expiries != lease_expiries_seen) {
				fprintf(stderr,
					"zte-g7615-oltd: kernel TX lease expiry detected (%u -> %u), resetting PON path\n",
					lease_expiries_seen, expiries);
				lease_expiries_seen = expiries;
				rc = recover_after_lease_expiry();
				if (rc) {
					fprintf(stderr,
						"zte-g7615-oltd: lease recovery failed: %s\n",
						strerror(-rc));
					stop_laser();
					omci_olt_close(&g_ctx);
					g7615_hal_close(fd);
					return 1;
				}
				fprintf(stderr,
					"zte-g7615-oltd: FPGA PON path reset, discovery active\n");
				next_lease_ms = mono_ms() + LEASE_FEED_MS;
				continue;
			}
			rc = lease_feed();
			if (rc)
				fprintf(stderr,
					"zte-g7615-oltd: TX lease refresh failed: %s\n",
					strerror(-rc));
			next_lease_ms = now + LEASE_FEED_MS;
		}
		usleep(5000);
	}

	fprintf(stderr, "zte-g7615-oltd: stopping\n");
	stop_laser();
	omci_olt_close(&g_ctx);
	g7615_hal_close(fd);
	return 0;
}
