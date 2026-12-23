// Runs the parport_dac driver on the dual DAC81401 board against simulated
// DACs. No hardware: the ppdev backend's ioctls are redirected to a model that
// decodes the DB25 pins the way the chips do (SLASEH4A 6.5, 7.1).

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <linux/parport.h>
#include <linux/ppdev.h>
#include "anyloop.h"

static int fake_open(const char *path, int flags, ...);
static int fake_close(int fd);
static int fake_ioctl(int fd, unsigned long request, ...);

// not the bench's real one, which would change what is being tested
#define PARPORT_DAC_HW_FILE "parport_dac_dual_test_hw.json"
#define PARPORT_DAC_PCI_FILE "parport_dac_dual_test_pci.json"

// the driver itself, with its system calls redirected
#define open fake_open
#define close fake_close
#define ioctl fake_ioctl
#include "parport_dac.c"
#undef open
#undef close
#undef ioctl

#define SCLK 0x01
#define SYNC 0x02

struct chip {
	int lane;		// data pin its SDIN is on, as JP1/JP2 pick it
	uint16_t reg[64];
	uint32_t shift, prev, out;
	int nbits;
	bool sdo, alarm;
	int updates;		// output updates since the last clear
	long updated_at;	// cycle number of the latest
	int bad_writes;		// writes to registers this part reserves
	int corrupt;		// corrupt this many incoming frames
};

static struct chip chips[2];
static uint8_t pins;
static long cycles;
static bool stuck_fault;

static void chip_reset(struct chip *c)
{
	memset(c->reg, 0, sizeof c->reg);
	c->reg[DAC_REG_DEVICEID] = 0x0A70;
	c->reg[DAC_REG_SPICONFIG] = 0x0AA4;
	c->reg[DAC_REG_GENCONFIG] = 0x4000;
	c->reg[DAC_REG_DACPWDWN] = 0xFFFF;
	c->alarm = false;
	c->prev = 0;
}

static void board_reset(void)
{
	memset(chips, 0, sizeof chips);
	chips[0].lane = 2;
	chips[1].lane = 3;
	chip_reset(&chips[0]);
	chip_reset(&chips[1]);
	pins = SCLK | SYNC;
	cycles = 0;
	stuck_fault = false;
}

static bool chip_crc(const struct chip *c)
{
	return c->reg[DAC_REG_SPICONFIG] & 0x0010;
}

static void chip_cycle_end(struct chip *c)
{
	bool crc = chip_crc(c);
	if (c->nbits < (crc ? 32 : 24)) return;	// too short: ignored
	uint32_t content = crc ? c->shift >> 8 : c->shift;
	if (crc) {
		uint8_t b[4] = {(uint8_t)(c->shift >> 24),
			(uint8_t)(c->shift >> 16), (uint8_t)(c->shift >> 8),
			(uint8_t)c->shift};
		if (c->corrupt > 0 ? c->corrupt-- : 0) b[1] ^= 0x10;
		if (crc8_atm(b, 4)) {
			c->alarm = true;
			c->prev = 0x400000;
			return;
		}
	}
	c->prev = content;
	if (content >> 23) return;	// read command
	uint8_t addr = (content >> 16) & 0x3F;
	uint16_t val = content & 0xFFFF;
	switch (addr) {
	case 0x00:
		break;
	case 0x0E:
		if ((val & 0xF) == 0xA) chip_reset(c);
		if (val & 0x0100) c->alarm = false;
		break;
	case 0x10:
		c->updates++;
		c->updated_at = cycles;
		// fall through
	case 0x03: case 0x04: case 0x09: case 0x0A:
		c->reg[addr] = val;
		break;
	default:
		c->bad_writes++;
	}
}

static void port_write(uint8_t v)
{
	bool falling = (pins & SCLK) && !(v & SCLK);
	if ((pins & SYNC) && !(v & SYNC)) {
		cycles++;
		for (int i = 0; i < 2; i++) {
			struct chip *c = &chips[i];
			uint32_t e = c->prev;
			c->shift = 0;
			c->nbits = 0;
			c->sdo = false;
			// answer a read with the register, echo a write
			if ((e >> 23) & 1)
				e = (e & 0xFF0000) | c->reg[(e >> 16) & 0x3F];
			else if (!chip_crc(c))
				e &= 0xFF0000;
			c->out = e << 8;
			if (chip_crc(c)) {
				uint8_t b[3] = {(uint8_t)(e >> 16),
					(uint8_t)(e >> 8), (uint8_t)e};
				c->out |= crc8_atm(b, 3);
			}
		}
	} else if (!(pins & SYNC) && (v & SYNC)) {
		for (int i = 0; i < 2; i++) chip_cycle_end(&chips[i]);
	} else if (!(v & SYNC) && falling) {
		for (int i = 0; i < 2; i++) {
			struct chip *c = &chips[i];
			c->sdo = (c->out >> 31)
				&& (c->reg[DAC_REG_SPICONFIG] & 0x4);
			c->out <<= 1;
			if (c->nbits >= (chip_crc(c) ? 32 : 24)) continue;
			c->shift = (c->shift << 1) | ((v >> c->lane) & 1);
			c->nbits++;
		}
	}
	pins = v;
}

static int fake_open(const char *path, int flags, ...)
{
	(void)path; (void)flags;
	return 3;
}

static int fake_close(int fd)
{
	(void)fd;
	return 0;
}

static int fake_ioctl(int fd, unsigned long request, ...)
{
	(void)fd;
	if (request != PPWDATA && request != PPRSTATUS) return 0;
	va_list ap;
	va_start(ap, request);
	void *arg = va_arg(ap, void *);
	va_end(ap);
	if (request == PPWDATA) {
		port_write(*(unsigned char *)arg);
	} else {
		bool sdo = chips[0].sdo || chips[1].sdo;
		bool fault = chips[0].alarm || chips[1].alarm || stuck_fault;
		// the 74LVC1G06s invert SDO; FAULT is active low
		*(unsigned char *)arg = (unsigned char)
			((sdo ? 0 : 0x40) | (fault ? 0 : 0x08));
	}
	return 0;
}

static double chip_volts(const struct chip *c)
{
	assert(!(c->reg[DAC_REG_SPICONFIG] & 0x20));	// device active
	assert(!(c->reg[DAC_REG_DACPWDWN] & 1));	// output on
	for (size_t i = 0; i < dac_range_count; i++)
		if (dac_ranges[i].code == c->reg[DAC_REG_DACRANGE])
			return code_to_volts(c->reg[0x10], dac_ranges[i].vmin,
				dac_ranges[i].vmax);
	assert(0);
	return NAN;
}

static struct aylp_device dev;

/** Init with the given params; returns what init returned. */
static int start(const char *json)
{
	memset(&dev, 0, sizeof dev);
	dev.params = json_tokener_parse(json);
	assert(dev.params);
	return parport_dac_init(&dev);
}

static void step(double a, double b)
{
	struct aylp_state state = {0};
	state.vector = gsl_vector_alloc(2);
	gsl_vector_set(state.vector, 0, a);
	gsl_vector_set(state.vector, 1, b);
	assert(!parport_dac_proc(&dev, &state));
	gsl_vector_free(state.vector);
}

static void stop(void)
{
	assert(pins & SYNC);
	assert(!chips[0].bad_writes && !chips[1].bad_writes);
	parport_dac_fini(&dev);
	json_object_put(dev.params);
}

static void rejects(const char *json)
{
	board_reset();
	assert(start(json) == -1);
	assert(cycles == 0);	// refused before touching the DACs
	parport_dac_fini(&dev);
	json_object_put(dev.params);
}

#define NEAR(x, y) assert(fabs((x) - (y)) < 1e-3)
#define DUAL "\"backend\":\"ppdev\",\"board\":\"dual_dac81401\"," \
	"\"channel\":[0,1],\"index\":[0,1],\"range\":\"+-5\""

static void test_parallel_update(const char *json, bool crc)
{
	board_reset();
	assert(!start(json));
	for (int i = 0; i < 2; i++) {
		assert(chip_crc(&chips[i]) == crc);
		assert(chips[i].reg[DAC_REG_GENCONFIG] == 0x4000);
		assert(!(chips[i].reg[DAC_REG_SPICONFIG] & 0x4));
	}
	NEAR(chip_volts(&chips[0]), 0.0);
	long before = cycles;
	step(1.25, -3.5);
	// one frame, a different voltage on each, updated by the same edge
	assert(cycles == before + 1);
	NEAR(chip_volts(&chips[0]), 1.25);
	NEAR(chip_volts(&chips[1]), -3.5);
	assert(chips[0].updated_at == chips[1].updated_at);
	stop();
}

static void write_file(const char *path, const char *json)
{
	FILE *f = fopen(path, "w");
	assert(f);
	assert(fputs(json, f) >= 0);
	assert(!fclose(f));
}

static void hw_file(const char *json)
{
	write_file(PARPORT_DAC_HW_FILE, json);
}

// what the bench's run configs look like: nothing about the board
#define RUN "\"backend\":\"ppdev\",\"channel\":[0,1],\"index\":[0,1]," \
	"\"range\":\"+-5\""

static void test_hw_file(void)
{
	struct aylp_parport_dac_data *d;

	// the file turns an untouched run config into a dual-board one
	hw_file("{\"_note\":\"x\",\"board\":\"dual_dac81401\","
		"\"reference\":\"internal\",\"lane_bits\":[5,6],"
		"\"crc\":true,\"delay_ns\":7}");
	board_reset();
	chips[0].lane = 5;
	chips[1].lane = 6;
	assert(!start("{" RUN "}"));
	d = dev.device_data;
	assert(is_dual(d) && d->crc && d->fault_check && d->delay_ns == 7);
	assert(chips[0].reg[DAC_REG_GENCONFIG] == 0x0000);
	step(1, 2);
	NEAR(chip_volts(&chips[0]), 1.0);
	NEAR(chip_volts(&chips[1]), 2.0);
	stop();

	// the run config wins, one param at a time
	board_reset();
	assert(!start("{" RUN ",\"lane_bits\":[2,3],\"delay_ns\":0,"
		"\"reference\":\"external\"}"));
	d = dev.device_data;
	assert(is_dual(d) && d->crc && d->delay_ns == 0);
	assert(chips[1].reg[DAC_REG_GENCONFIG] == 0x4000);
	step(1, 2);
	NEAR(chip_volts(&chips[1]), 2.0);
	stop();

	// naming the other board drops the file's board settings, not the rest
	board_reset();
	assert(!start("{" RUN ",\"board\":\"dac81404\"}"));
	d = dev.device_data;
	assert(!is_dual(d) && !d->crc && !d->ref_external && !d->sdo_invert);
	assert(d->sdin_bit == 1 && d->sync_bit == 2 && d->delay_ns == 7);
	parport_dac_fini(&dev);
	json_object_put(dev.params);

	// a file that can't be right stops init instead of being skipped
	hw_file("{\"borad\":\"dual_dac81401\"}");
	rejects("{" RUN "}");
	hw_file("{\"scale\":[1,1]}");
	rejects("{" RUN "}");
	hw_file("{\"board\":\"dual\"}");
	rejects("{" RUN "}");
	hw_file("[1]");
	rejects("{" RUN "}");
	hw_file("{\"board\":");
	rejects("{" RUN "}");

	// a file that leaves the board out hasn't chosen one
	hw_file("{\"delay_ns\":7}");
	rejects("{" RUN "}");

	// the 4-channel board, chosen in the file
	hw_file("{\"board\":\"dac81404\"}");
	board_reset();
	assert(!start("{" RUN "}"));
	assert(!is_dual((struct aylp_parport_dac_data *)dev.device_data));
	parport_dac_fini(&dev);
	json_object_put(dev.params);

	// its reference setting mustn't get in the way of a pico-link config
	hw_file("{\"board\":\"dac81404\",\"reference\":\"internal\"}");
	board_reset();
	assert(!start("{" RUN ",\"link\":\"pico\"}"));
	parport_dac_fini(&dev);
	json_object_put(dev.params);
	rejects("{" RUN ",\"link\":\"pico\",\"reference\":\"internal\"}");

	// the card's address comes from its own file, and a config still wins
	write_file(PARPORT_DAC_PCI_FILE, "{\"pci\":\"0000:0a:00.2\"}");
	board_reset();
	assert(!start("{" RUN "}"));
	d = dev.device_data;
	assert(!strcmp(d->pci, "0000:0a:00.2") && !is_dual(d));
	parport_dac_fini(&dev);
	json_object_put(dev.params);
	board_reset();
	assert(!start("{" RUN ",\"pci\":\"0000:0b:00.2\"}"));
	d = dev.device_data;
	assert(!strcmp(d->pci, "0000:0b:00.2"));
	parport_dac_fini(&dev);
	json_object_put(dev.params);
	// without one, the backend that needs it refuses
	assert(!remove(PARPORT_DAC_PCI_FILE));
	rejects("{" RUN ",\"backend\":\"mmio\"}");

	// no file and no board in the config: refuse. A board in the config is
	// enough (every test after this one), and the pico link needs neither.
	assert(!remove(PARPORT_DAC_HW_FILE));
	rejects("{" RUN "}");
	board_reset();
	assert(!start("{" RUN ",\"link\":\"pico\"}"));
	parport_dac_fini(&dev);
	json_object_put(dev.params);
}

int main(void)
{
	log_init(LOG_FATAL);
	remove(PARPORT_DAC_HW_FILE);
	remove(PARPORT_DAC_PCI_FILE);
	test_hw_file();

	test_parallel_update("{" DUAL "}", false);
	test_parallel_update("{" DUAL ",\"crc\":true}", true);
	// a config that asked the quad DAC for a synchronous update still works
	test_parallel_update("{" DUAL ",\"sync_update\":true}", false);

	// the reference setting reaches both chips
	board_reset();
	assert(!start("{" DUAL ",\"reference\":\"internal\"}"));
	assert(chips[0].reg[DAC_REG_GENCONFIG] == 0x0000);
	assert(chips[1].reg[DAC_REG_GENCONFIG] == 0x0000);
	stop();

	// lane_bits follows the jumpers
	board_reset();
	chips[0].lane = 7;
	chips[1].lane = 4;
	assert(!start("{" DUAL ",\"lane_bits\":[7,4]}"));
	step(2, 3);
	NEAR(chip_volts(&chips[0]), 2.0);
	NEAR(chip_volts(&chips[1]), 3.0);
	stop();

	// skip_unchanged: an unchanged channel gets a NOP, and two unchanged
	// channels cost no frame
	board_reset();
	assert(!start("{" DUAL ",\"skip_unchanged\":true}"));
	step(1, 1);
	chips[0].updates = chips[1].updates = 0;
	step(1, 2);
	assert(chips[0].updates == 0 && chips[1].updates == 1);
	long before = cycles;
	step(1, 2);
	assert(cycles == before);
	stop();

	// a single output leaves the other DAC powered down
	board_reset();
	assert(!start("{\"backend\":\"ppdev\",\"board\":\"dual_dac81401\","
		"\"channel\":1,\"range\":\"0-10\"}"));
	step(4, 0);
	NEAR(chip_volts(&chips[1]), 4.0);
	assert(chips[0].reg[DAC_REG_DACPWDWN] & 1);
	stop();

	// auto-ranging moves one DAC's range and leaves the other's alone
	board_reset();
	assert(!start("{" DUAL ",\"range_max\":\"+-10\"}"));
	step(8, 1);
	assert(chips[0].reg[DAC_REG_DACRANGE] == 0x6);
	assert(chips[1].reg[DAC_REG_DACRANGE] == 0x5);
	NEAR(chip_volts(&chips[0]), 8.0);
	NEAR(chip_volts(&chips[1]), 1.0);
	stop();

	// verify reads each DAC back through the shared, inverted SDO line,
	// and still updates both at once first
	for (int crc = 0; crc < 2; crc++) {
		board_reset();
		assert(!start(crc ? "{" DUAL ",\"verify\":true,\"crc\":true}"
			: "{" DUAL ",\"verify\":true}"));
		step(1, 2);
		struct aylp_parport_dac_data *d = dev.device_data;
		assert(!d->diag_verify_fail && !d->diag_verify_unconfirmed);
		assert(d->verify_confirmed[0] && d->verify_confirmed[1]);
		NEAR(chip_volts(&chips[0]), 1.0);
		NEAR(chip_volts(&chips[1]), 2.0);
		// and it can fail: read the line with the wrong polarity
		d->sdo_invert = false;
		step(1, 2);
		assert(d->diag_verify_fail + d->diag_verify_unconfirmed == 2);
		stop();
	}

	// a DAC left in CRC mode by an earlier run is recovered by the reset
	board_reset();
	assert(!start("{" DUAL ",\"crc\":true}"));
	stop();
	assert(chip_crc(&chips[0]));
	assert(!start("{" DUAL "}"));
	assert(!chip_crc(&chips[0]));
	step(1, 2);
	NEAR(chip_volts(&chips[1]), 2.0);
	stop();

	// a corrupted frame raises FAULT; the voltage is re-sent, FAULT cleared
	board_reset();
	assert(!start("{" DUAL ",\"crc\":true}"));
	chips[1].corrupt = 1;
	step(1, 2);
	assert(!chips[1].alarm);
	NEAR(chip_volts(&chips[0]), 1.0);
	NEAR(chip_volts(&chips[1]), 2.0);
	// ...and a FAULT that won't clear doesn't cost recovery every iteration
	stuck_fault = true;
	step(1, 2);
	before = cycles;
	step(1, 3);
	assert(cycles == before + 1);
	NEAR(chip_volts(&chips[1]), 3.0);
	stop();

	// a configuration frame lost at init is repaired by configuring again
	board_reset();
	chips[0].corrupt = 1;
	assert(!start("{" DUAL ",\"crc\":true}"));
	step(1, 2);
	NEAR(chip_volts(&chips[0]), 1.0);
	stop();

	rejects("{\"board\":\"dac81402\"}");
	rejects("{\"board\":\"dac81404\",\"reference\":\"ext\"}");
	rejects("{" DUAL ",\"channel\":[0,2]}");
	rejects("{" DUAL ",\"channel\":[1,1]}");
	rejects("{" DUAL ",\"lane_bits\":[2,2]}");
	rejects("{" DUAL ",\"lane_bits\":[1,2]}");
	rejects("{" DUAL ",\"sdin_bit\":1}");
	rejects("{" DUAL ",\"link\":\"pico\"}");
	rejects("{\"board\":\"dac81404\",\"lane_bits\":[2,3]}");

	puts("parport_dac dual DAC81401 tests passed");
	return 0;
}
