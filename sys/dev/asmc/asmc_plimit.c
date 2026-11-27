/*-
 * Copyright (c) 2026 James Kane
 *
 * SPDX-License-Identifier: BSD-2-Clause
 */

/*
 * Platform power limit.
 *
 * On the 2013 Mac Pro the SMC watches the whole machine and, under a
 * combined CPU and GPU load, raises a limit by itself: MSLT (a float, 0 to
 * 100) climbs to 100 within about 20 s, with MSLG (GPU) and MSTc (CPU)
 * beside it.  It enforces the CPU side itself, through PROCHOT#, but the
 * GPUs are left to the OS: macOS drops both D700s to their lowest clocks.
 * The limit latches and clears by itself once the machine has cooled
 * (about 58 C on both GPU dies and the CPU).  The SMC computes all of this
 * the same way under FreeBSD; nothing has to be written to it.
 *
 * This polls MSLT and fires the platform_power_limit event when the limit
 * comes on or goes off, so a GPU driver can follow it.  While it comes on
 * MSLT falls back to 0 within seconds of the GPUs dropping (system power
 * goes from about 300 W to 190 W) and rises again about 10 s after they
 * come back, so the limit goes off only after MSLT has read 0 for
 * ASMC_PLIMIT_OFF_SAMPLES samples in a row, longer than that swing; macOS
 * also holds the GPUs down from the first rise.  While the limit is on it is
 * sent again on every sample, so a listener that registers late (a GPU
 * driver loaded while the limit is latched) still hears it; listeners act
 * only on a change.  At detach and suspend an active limit is reported off,
 * so nothing stays capped with no one left to release it.
 *
 * Only models in the table poll; elsewhere this does nothing.
 */

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/endian.h>
#include <sys/eventhandler.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/sx.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/taskqueue.h>

#include <dev/asmc/asmcvar.h>

#define	ASMC_PLIMIT_INTERVAL	2	/* seconds between samples */
#define	ASMC_PLIMIT_OFF_SAMPLES	15	/* zero samples (30 s) before off */

#define	ASMC_KEY_PLIMIT		"MSLT"	/* flt, the limit, 0..100 */
#define	ASMC_KEY_PLIMIT_GPU	"MSLG"	/* ui8, GPU limit step */
#define	ASMC_KEY_PLIMIT_CPU	"MSTc"	/* ui8, CPU limit step */

static const char *const asmc_plimit_models[] = {
	"MacPro6,1",
};

/*
 * The integer part of a little-endian IEEE single, clamped to 0..1000,
 * without using the FPU.  Negative values count as 0.
 */
static int
asmc_plimit_flt(const uint8_t *buf)
{
	uint32_t bits, mant;
	int exp;

	bits = le32dec(buf);
	if (bits & 0x80000000)
		return (0);
	exp = (int)((bits >> 23) & 0xff) - 127;
	if (exp < 0)
		return (0);
	if (exp > 9)
		return (1000);
	mant = (bits & 0x7fffff) | 0x800000;
	return (MIN((int)(mant >> (23 - exp)), 1000));
}

/* Sends the state to the event's listeners: each sample while on, once off. */
static void
asmc_plimit_set(struct asmc_softc *sc, bool active)
{

	sx_assert(&sc->sc_plimit_sx, SA_XLOCKED);
	if (!active && !sc->sc_plimit_active)
		return;
	sc->sc_plimit_active = active;
	EVENTHANDLER_INVOKE(platform_power_limit, active ? 1 : 0);
}

static void
asmc_plimit_task(void *arg, int pending __unused)
{
	device_t dev = arg;
	struct asmc_softc *sc = device_get_softc(dev);
	uint8_t buf[4];

	sx_xlock(&sc->sc_plimit_sx);
	if (!sc->sc_plimit_running) {
		sx_xunlock(&sc->sc_plimit_sx);
		return;
	}

	/* A failed read keeps the last state. */
	if (asmc_key_read(dev, ASMC_KEY_PLIMIT, buf, 4) == 0) {
		uint32_t bits = le32dec(buf);

		sc->sc_plimit_level = asmc_plimit_flt(buf);
		/* On for any positive value, even below 1. */
		if (bits != 0 && (bits & 0x80000000) == 0) {
			sc->sc_plimit_zeros = 0;
			asmc_plimit_set(sc, true);
		} else if (sc->sc_plimit_active)
			asmc_plimit_set(sc,
			    ++sc->sc_plimit_zeros < ASMC_PLIMIT_OFF_SAMPLES);
	}
	if (asmc_key_read(dev, ASMC_KEY_PLIMIT_GPU, buf, 1) == 0)
		sc->sc_plimit_gpu = buf[0];
	if (asmc_key_read(dev, ASMC_KEY_PLIMIT_CPU, buf, 1) == 0)
		sc->sc_plimit_cpu = buf[0];

	taskqueue_enqueue_timeout(taskqueue_thread, &sc->sc_plimit_task,
	    ASMC_PLIMIT_INTERVAL * hz);
	sx_xunlock(&sc->sc_plimit_sx);
}

static void
asmc_plimit_start(device_t dev)
{
	struct asmc_softc *sc = device_get_softc(dev);

	sx_xlock(&sc->sc_plimit_sx);
	if (!sc->sc_plimit_running) {
		sc->sc_plimit_running = true;
		sc->sc_plimit_zeros = 0;
		taskqueue_enqueue_timeout(taskqueue_thread,
		    &sc->sc_plimit_task, 0);
	}
	sx_xunlock(&sc->sc_plimit_sx);
}

static void
asmc_plimit_stop(device_t dev)
{
	struct asmc_softc *sc = device_get_softc(dev);

	sx_xlock(&sc->sc_plimit_sx);
	sc->sc_plimit_running = false;
	sx_xunlock(&sc->sc_plimit_sx);

	/* A task already running sees running == false and does not re-arm. */
	taskqueue_cancel_timeout(taskqueue_thread, &sc->sc_plimit_task, NULL);
	taskqueue_drain_timeout(taskqueue_thread, &sc->sc_plimit_task);

	sx_xlock(&sc->sc_plimit_sx);
	asmc_plimit_set(sc, false);
	sx_xunlock(&sc->sc_plimit_sx);
}

void
asmc_plimit_attach(device_t dev)
{
	struct asmc_softc *sc = device_get_softc(dev);
	struct sysctl_ctx_list *ctx;
	struct sysctl_oid *node;
	char type[ASMC_TYPELEN + 1];
	uint8_t len;
	char *product;
	bool found = false;

	product = kern_getenv("smbios.system.product");
	if (product == NULL)
		return;
	for (unsigned int i = 0; i < nitems(asmc_plimit_models); i++)
		if (strcmp(product, asmc_plimit_models[i]) == 0)
			found = true;
	freeenv(product);
	if (!found)
		return;
	if (asmc_key_getinfo(dev, ASMC_KEY_PLIMIT, &len, type) != 0 ||
	    len != 4 || strncmp(type, "flt ", ASMC_TYPELEN) != 0) {
		device_printf(dev, "power limit: %s is not a 4-byte flt\n",
		    ASMC_KEY_PLIMIT);
		return;
	}

	sc->sc_plimit_enabled = true;
	sx_init(&sc->sc_plimit_sx, "asmc power limit");
	TIMEOUT_TASK_INIT(taskqueue_thread, &sc->sc_plimit_task, 0,
	    asmc_plimit_task, dev);

	ctx = device_get_sysctl_ctx(dev);
	node = SYSCTL_ADD_NODE(ctx,
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
	    "plimit", CTLFLAG_RD | CTLFLAG_MPSAFE, 0,
	    "Platform power limit the SMC raises under load");
	SYSCTL_ADD_BOOL(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "active",
	    CTLFLAG_RD, &sc->sc_plimit_active, 0,
	    "The limit is on (GPUs are asked to run at their lowest level)");
	SYSCTL_ADD_INT(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "level",
	    CTLFLAG_RD, &sc->sc_plimit_level, 0, "MSLT, 0..100");
	SYSCTL_ADD_INT(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "gpu",
	    CTLFLAG_RD, &sc->sc_plimit_gpu, 0, "MSLG, the GPU limit step");
	SYSCTL_ADD_INT(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "cpu",
	    CTLFLAG_RD, &sc->sc_plimit_cpu, 0, "MSTc, the CPU limit step");

	asmc_plimit_start(dev);
}

void
asmc_plimit_detach(device_t dev)
{
	struct asmc_softc *sc = device_get_softc(dev);

	if (!sc->sc_plimit_enabled)
		return;
	asmc_plimit_stop(dev);
	sx_destroy(&sc->sc_plimit_sx);
	sc->sc_plimit_enabled = false;
}

void
asmc_plimit_suspend(device_t dev)
{
	struct asmc_softc *sc = device_get_softc(dev);

	if (sc->sc_plimit_enabled)
		asmc_plimit_stop(dev);
}

void
asmc_plimit_resume(device_t dev)
{
	struct asmc_softc *sc = device_get_softc(dev);

	if (sc->sc_plimit_enabled)
		asmc_plimit_start(dev);
}
