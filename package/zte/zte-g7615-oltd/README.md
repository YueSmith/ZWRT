# zte-g7615-oltd

Native 64-bit GPON OLT daemon for the **ZTE ZXHN G7615 V1** (`ZX279132` +
external Xilinx FPGA). It replaces the 32-bit vendor `xpondrvARM32.bin`
runtime with a standalone daemon using only ZWRT kernel interfaces:

- `/dev/peripheral` (`ioctl` `0x35`/`0x36`) for the 15-bit FPGA PON-MAC
  register and indirect-table space,
- `mini-olt` for downstream/upstream PLOAM and OMCI over the `0x0701` path,
- `fttr0` for the `0x0702` GEM data path and shared FTTR FDB,
- `/sys/bus/spi/devices/spi0.0/tx_lease_ms` for the kernel TX fail-safe lease.

No vendor userspace binary, 32-bit glibc runtime, `libminiolt.so`,
`libctsgw.so`, or `minioltdebug` interface is required.

## Files

| File | Purpose |
| --- | --- |
| `src/g7615_hal.c`, `src/g7615_hal.h` | FPGA PON-MAC HAL: raw register I/O, TX gate, 51-write init/table clear, SN/ranging window, PLOAM TX/RX, OMCC/data staging. |
| `src/zte_g7615_oltd.c` | Daemon main loop, PLOAM discovery/ranging/password/config state machine, periodic O5 discovery, OMCI glue, kernel lease monitoring and lease-expiry recovery. |
| `src/oltd_omci.c` | Baseline OMCI provisioning engine adapted from `zte-fttrd` for the V1 `mini-olt` transport. |
| `src/loid_auth.c`, `src/zte_fttrd.h` | Reused hardware-independent ONU auth/context helpers. |
| `files/zte-g7615-oltd.init` | `procd` service with respawn. |
| `files/zte_g7615_oltd.config` | UCI defaults: enabled, auto-bridge `fttr0` into `br-lan` once. |
| `files/96_zte-g7615-bridge` | First-boot `uci-defaults` script that adds `fttr0` to `br-lan`. |
| `files/97_zte-g7615-no-dhcp` | First-boot `uci-defaults` script that disables IPv4 DHCP and IPv6 DHCPv6/RA/NDP servers on `lan`/`wan`. |

## Hardware path and protocol sequence

The G7615 V1 external FPGA data path is provided by kernel patches 743, 744
and 745: XMAC0 / XPCS0 / UniSerDes lane 0, native `hw_port = 5`;
`mini-olt` is the `0x0701` control netdev and `fttr0` is the `0x0702` data
netdev. ZX201 ZFP/PPU/ZCAM microcode and controls are never touched.

The daemon sequence (recovered from a read-only oracle trace of the vendor
stack) is:

1. Force `dtx_tx_cfg` (`0x4400`) to `0x35` (TX off).
2. Run the 51 direct PON-MAC configuration writes, clearing URSM/URX/DBA
   tables while TX is off, then verify TX is still off.
3. Bring up `mini-olt`/`fttr0`, open the `AF_PACKET` OMCI socket, arm a
   5 s kernel TX lease, then write `dtx_tx_cfg = 0x36` and verify TX on.
4. Discovery: broadcast `0xff/0x01` + `0xff/0x14` PLOAM and open the
   DBA mem3 SN window. On the serial-number response, enable T-CONT and
   send `Assign_ONU-ID` (`0x03`).
5. Ranging: open the ranging window, compute EqD from upstream `info3`/
   `info4`, send `Ranging_Time` (`0x04`), stage the OMCC T-CONT, send
   `Request_Password` (`0x09`, one copy), and wait for three identical
   `PLOAMu` password responses.
6. Configuration: send/ACK the six baseline PLOAM steps (`Configure_Port_ID`
   OMCI, `Encrypted_Port_ID` OMCI, `BER_Interval`, `Encrypted_Port_ID` data,
   `Assign_Alloc_ID` OMCI/data).
7. Stage data path: URX T-CONT, URSM GEM mapping (OMCI GEM `0x0001` to
   destination 2; data GEM `0x0100` to destination 1), EDTX mapping, DBA
   T-CONT entries for omcc/data and dynamic T-CONT enable.
8. OMCI baseline provisioning on `mini-olt`: MIB Reset, MIB Upload/Next,
   OLT-G, UNI/VEIP/T-CONT configuration, then keep serving OMCI.
9. In O5, repeat the SN broadcast and SN window every 10 s so a rebooted or
   reconnected ONU is discovered and re-provisioned without restarting the
   daemon.

## PLOAM / FPGA register notes

- Downstream PLOAM: write `0x44a1..0x44a3` big-endian words, then
  `0x44a0 = (copies << 1) | 1` (`3` copies = `0x7`, `1` copy = `0x3`).
- Upstream PLOAM: read `0x4226..0x422b`, `info3=0x4229`, `info4=0x422a`,
  status `0x422c` bit0; pop with a write of `1` to `0x422c`.
- SN window: DBA memory 3, four 64-bit entries; the third entry's high word
  changes from `0xd00fe400` (SN) to `0xc8001400` (ranging); trigger through
  `DBA_CPU_CTRL` (`0x4aca`) bit4.
- TX gate: `dtx_tx_cfg` `0x35` off (`txen=0`, `pondis_soft=1`), `0x36` on
  (`txen=1`, `pondis_soft=0`).

## Kernel TX lease fail-safe

`tx_lease_ms` / `tx_lease_state` are provided by
`744-spi-g7615-fpga-laser-lease.patch`:

- Writing `500..30000` ms arms/re-arms the lease; writing `0` disarms it.
- The daemon refreshes a 5 s lease every second and requires the lease to
  arm before turning TX on.
- If the lease expires (daemon killed, stopped, or blocked), the kernel
  writes `dtx_tx_cfg = 0x35` itself and increments `expiries`.
- The daemon polls the expiry counter; if it resumes after expiry it
  reinitializes the PON path, re-arms the lease, and restarts discovery.
- Driver removal forces TX off and cancels the lease work.
- A failed TX-off at shutdown keeps the lease armed so kernel expiry still
  forces the laser off.

## Configuration and validation

- `/etc/config/zte_g7615_oltd`: `global.main.enabled=1` and
  `auto_bridge=1` by default on boards with `/dev/peripheral`, `mini-olt`
  and `fttr0`; otherwise the init script exits cleanly.
- Default image policy disables the local IPv4 DHCP and IPv6 DHCPv6/RA/NDP
  servers (`ignore=1`, `dhcpv4=disabled`, `dhcpv6=disabled`, `ra=disabled`,
  `ndp=disabled` on `dhcp.lan`/`dhcp.wan`) so the upstream LAN remains the
  only DHCP server when `fttr0` is bridged into `br-lan`.
- Validated on G7615-2 RAM with RTL9601D: cold boot, O5, DHCP, bidirectional
  ping, clean stop, `SIGSTOP` lease expiry -> TX off/RTL O1, automatic
  recovery after `SIGCONT`, `SIGKILL`/procd respawn, and RTL full reboot
  re-registration through the O5 periodic discovery window.
- K662D interoperability and NAND sysupgrade are not covered by this
  package validation.
