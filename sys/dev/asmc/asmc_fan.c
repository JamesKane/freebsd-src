/*-
 * Copyright (c) 2026 James Kane
 *
 * SPDX-License-Identifier: BSD-2-Clause
 */

/*
 * Fan floor policy.
 *
 * The SMC's own automatic curve reacts late on some models: on the 2013
 * Mac Pro the fan stays at its 790 rpm minimum until a GPU die passes about
 * 58 C, then ramps like an integrator and overshoots.  The SMC does honour
 * F<n>Mn as a floor under that curve while the fan stays automatic (and
 * overwrites F<n>Tg), so this raises only the minimum, from the hottest
 * sensor, and leaves the fan in automatic mode.  The SMC curve stays in
 * charge above the floor, and if this stops running the floor stays where
 * it was: it fails toward more cooling.
 *
 * A written minimum survives a warm reboot (a power-off clears it), so the
 * firmware minimum comes from the model table, not from F<n>Mn at attach,
 * and is written back at shutdown, detach and suspend.  A panic leaves the
 * floor raised.
 *
 * Only models in the table get a policy; elsewhere this does nothing.
 */

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/endian.h>
#include <sys/eventhandler.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/sx.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/taskqueue.h>

#include <dev/asmc/asmcvar.h>

#define	ASMC_FANPOL_SENSORS	4

/* A sensor class: floor rises linearly from start to full degrees C. */
struct asmc_fanpol_class {
	const char	*name;
	const char	*keys[ASMC_FANPOL_SENSORS];
	int		start;
	int		full;
};

struct asmc_fanpol_model {
	const char	*product;	/* smbios.system.product */
	int		fan;
	int		fwmin;		/* the firmware's own F<n>Mn, rpm */
	int		top;		/* the highest floor written, rpm */
	struct asmc_fanpol_class gpu;
	struct asmc_fanpol_class cpu;
};

/*
 * MacPro6,1: one fan for the CPU and both D700s on a shared heatsink.
 * The SMC reads both GPU dies without a GPU driver.
 *
 * Under macOS the SMC holds the fan at its maximum, about 2500 rpm at idle
 * and 2600 under load (the target and F0Mx both stop at 2600), and macOS
 * writes no fan key.  From a power-off, without macOS, the SMC curve sits
 * at 790 rpm until a GPU passes about 58 C and reaches about 2000 rpm only
 * minutes into a load.  With 24 CPU threads for five minutes that is
 * 80 C on the CPU die against 71 C at 2600 rpm.  Even at 2600 rpm, both
 * GPUs at about 80 W with the CPU loaded keep climbing past 85 C, so the
 * curve reaches the top early.
 */
static const struct asmc_fanpol_model asmc_fanpol_models[] = {
	{
		.product = "MacPro6,1",
		.fan = 0,
		.fwmin = 790,
		.top = 2600,
		.gpu = { "gpu", { "TG0D", "TG1D" }, 45, 65 },
		.cpu = { "cpu", { "TCXc", "TC0P" }, 55, 80 },
	},
};

#define	ASMC_FANPOL_INTERVAL	2	/* seconds between samples */
#define	ASMC_FANPOL_FALL_STEP	50	/* most the floor drops per sample */
#define	ASMC_FANPOL_FALL_BAND	100	/* demand must be this far below */

/* Writes F<n>Mn as s14.2 fixed point; attach checks the key is fpe2. */
static int
asmc_fanpol_setmin(device_t dev, int fan, int rpm)
{
	char key[ASMC_KEYLEN + 1];
	uint8_t buf[2];

	snprintf(key, sizeof(key), ASMC_KEY_FANMINSPEED, fan);
	be16enc(buf, (uint16_t)(rpm << 2));
	return (asmc_key_write(dev, key, buf, sizeof(buf)));
}

/*
 * The floor one class asks for, from its hottest sensor.  A failed read,
 * or a reading at or below 0 C or at or above 127 C (the SMC's "absent"
 * values), counts as hot.
 */
static int
asmc_fanpol_demand(device_t dev, const struct asmc_fanpol_model *m,
    const struct asmc_fanpol_class *c, int start, int full)
{
	int hottest, mc, t;

	hottest = -1;
	for (int i = 0; i < ASMC_FANPOL_SENSORS && c->keys[i] != NULL; i++) {
		if (asmc_sensor_read(dev, c->keys[i], &mc) != 0 ||
		    mc <= 0 || mc >= 127000)
			return (m->top);
		hottest = MAX(hottest, mc / 1000);
	}
	if (hottest < 0)
		return (m->fwmin);

	t = hottest;
	if (t <= start)
		return (m->fwmin);
	if (t >= full || full <= start)
		return (m->top);
	return (m->fwmin + (m->top - m->fwmin) * (t - start) / (full - start));
}

static void
asmc_fanpol_task(void *arg, int pending __unused)
{
	device_t dev = arg;
	struct asmc_softc *sc = device_get_softc(dev);
	const struct asmc_fanpol_model *m = sc->sc_fanpol_model;
	int demand, floor;

	sx_xlock(&sc->sc_fanpol_sx);
	if (!sc->sc_fanpol_running) {
		sx_xunlock(&sc->sc_fanpol_sx);
		return;
	}

	demand = MAX(
	    asmc_fanpol_demand(dev, m, &m->gpu, sc->sc_fanpol_gpu_start,
	    sc->sc_fanpol_gpu_full),
	    asmc_fanpol_demand(dev, m, &m->cpu, sc->sc_fanpol_cpu_start,
	    sc->sc_fanpol_cpu_full));
	demand = MIN(demand, sc->sc_fanpol_top);
	demand = MAX(demand, m->fwmin);

	/*
	 * Up at once; down slowly, and only past a band, except that with
	 * nothing asking for more the floor falls all the way to fwmin.
	 */
	floor = sc->sc_fanpol_floor;
	if (demand > floor)
		floor = demand;
	else if (demand < floor - ASMC_FANPOL_FALL_BAND ||
	    (demand == m->fwmin && floor > m->fwmin))
		floor = MAX(demand, floor - ASMC_FANPOL_FALL_STEP);

	/*
	 * Write when the floor moves, and every sample while it is raised so
	 * a stray minspeed write cannot keep the fan low.
	 */
	if ((floor != sc->sc_fanpol_floor || floor > m->fwmin) &&
	    asmc_fanpol_setmin(dev, m->fan, floor) == 0)
		sc->sc_fanpol_floor = floor;

	taskqueue_enqueue_timeout(taskqueue_thread, &sc->sc_fanpol_task,
	    ASMC_FANPOL_INTERVAL * hz);
	sx_xunlock(&sc->sc_fanpol_sx);
}

static void
asmc_fanpol_start(device_t dev)
{
	struct asmc_softc *sc = device_get_softc(dev);

	sx_assert(&sc->sc_fanpol_sx, SA_XLOCKED);
	if (sc->sc_fanpol_running)
		return;
	sc->sc_fanpol_running = true;
	/*
	 * Unknown until the first write (a warm reboot can leave one behind),
	 * so the first sample always writes.
	 */
	sc->sc_fanpol_floor = -1;
	taskqueue_enqueue_timeout(taskqueue_thread, &sc->sc_fanpol_task, 0);
}

/* Stops the task and gives the fan back its firmware minimum. */
static void
asmc_fanpol_stop(device_t dev)
{
	struct asmc_softc *sc = device_get_softc(dev);
	const struct asmc_fanpol_model *m = sc->sc_fanpol_model;

	sx_xlock(&sc->sc_fanpol_sx);
	sc->sc_fanpol_running = false;
	sx_xunlock(&sc->sc_fanpol_sx);

	/* A task already running sees running == false and does not re-arm. */
	taskqueue_cancel_timeout(taskqueue_thread, &sc->sc_fanpol_task, NULL);
	taskqueue_drain_timeout(taskqueue_thread, &sc->sc_fanpol_task);

	if (asmc_fanpol_setmin(dev, m->fan, m->fwmin) == 0)
		sc->sc_fanpol_floor = m->fwmin;
}

static void
asmc_fanpol_shutdown(void *arg, int howto __unused)
{

	/* After a panic, leave the floor raised. */
	if (KERNEL_PANICKED())
		return;
	asmc_fanpol_stop(arg);
}

static int
asmc_fanpol_sysctl_enabled(SYSCTL_HANDLER_ARGS)
{
	device_t dev = arg1;
	struct asmc_softc *sc = device_get_softc(dev);
	int error, v;

	v = sc->sc_fanpol_enabled;
	error = sysctl_handle_int(oidp, &v, 0, req);
	if (error != 0 || req->newptr == NULL)
		return (error);
	if (v != 0 && v != 1)
		return (EINVAL);
	if (v == sc->sc_fanpol_enabled)
		return (0);

	sc->sc_fanpol_enabled = v;
	if (v) {
		sx_xlock(&sc->sc_fanpol_sx);
		asmc_fanpol_start(dev);
		sx_xunlock(&sc->sc_fanpol_sx);
	} else
		asmc_fanpol_stop(dev);
	return (0);
}

/* The curve's tunables: degrees C, or rpm for the top. */
static int
asmc_fanpol_sysctl_param(SYSCTL_HANDLER_ARGS)
{
	device_t dev = arg1;
	struct asmc_softc *sc = device_get_softc(dev);
	int *p, error, v;

	switch (arg2) {
	case 0: p = &sc->sc_fanpol_gpu_start; break;
	case 1: p = &sc->sc_fanpol_gpu_full; break;
	case 2: p = &sc->sc_fanpol_cpu_start; break;
	case 3: p = &sc->sc_fanpol_cpu_full; break;
	case 4: p = &sc->sc_fanpol_top; break;
	default: return (EINVAL);
	}

	v = *p;
	error = sysctl_handle_int(oidp, &v, 0, req);
	if (error != 0 || req->newptr == NULL)
		return (error);
	if (arg2 == 4) {
		if (v < sc->sc_fanpol_model->fwmin || v > 4000)
			return (EINVAL);
	} else if (v < 20 || v > 110)
		return (EINVAL);

	sx_xlock(&sc->sc_fanpol_sx);
	*p = v;
	sx_xunlock(&sc->sc_fanpol_sx);
	return (0);
}

void
asmc_fanpol_attach(device_t dev)
{
	struct asmc_softc *sc = device_get_softc(dev);
	const struct asmc_fanpol_model *m = NULL;
	struct sysctl_ctx_list *ctx;
	struct sysctl_oid *node;
	char key[ASMC_KEYLEN + 1];
	char type[ASMC_TYPELEN + 1];
	uint8_t len;
	char *product;

	product = kern_getenv("smbios.system.product");
	if (product == NULL)
		return;
	for (unsigned int i = 0; i < nitems(asmc_fanpol_models); i++)
		if (strcmp(product, asmc_fanpol_models[i].product) == 0)
			m = &asmc_fanpol_models[i];
	freeenv(product);
	if (m == NULL || m->fan >= sc->sc_nfan)
		return;
	/* sc_is_t2 is set for any MMIO SMC, so check the encoding itself. */
	snprintf(key, sizeof(key), ASMC_KEY_FANMINSPEED, m->fan);
	if (asmc_key_getinfo(dev, key, &len, type) != 0 || len != 2 ||
	    strncmp(type, "fpe2", ASMC_TYPELEN) != 0) {
		device_printf(dev, "fan policy: %s is not a 2-byte fpe2\n", key);
		return;
	}

	sc->sc_fanpol_model = m;
	sc->sc_fanpol_gpu_start = m->gpu.start;
	sc->sc_fanpol_gpu_full = m->gpu.full;
	sc->sc_fanpol_cpu_start = m->cpu.start;
	sc->sc_fanpol_cpu_full = m->cpu.full;
	sc->sc_fanpol_top = m->top;
	sc->sc_fanpol_enabled = 1;
	sx_init(&sc->sc_fanpol_sx, "asmc fan policy");
	TIMEOUT_TASK_INIT(taskqueue_thread, &sc->sc_fanpol_task, 0,
	    asmc_fanpol_task, dev);

	ctx = device_get_sysctl_ctx(dev);
	node = SYSCTL_ADD_NODE(ctx,
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
	    "fanpolicy", CTLFLAG_RD | CTLFLAG_MPSAFE, 0,
	    "Fan floor policy: raises the minimum from temperature");
	SYSCTL_ADD_PROC(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "enabled",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, 0,
	    asmc_fanpol_sysctl_enabled, "I",
	    "Run the policy (0 restores the firmware minimum)");
	SYSCTL_ADD_INT(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "floor",
	    CTLFLAG_RD, &sc->sc_fanpol_floor, 0, "Last minimum written, rpm");
	SYSCTL_ADD_INT(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "fwmin",
	    CTLFLAG_RD, __DECONST(int *, &m->fwmin), 0,
	    "Firmware minimum, rpm");
	SYSCTL_ADD_PROC(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "gpu_start",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, 0,
	    asmc_fanpol_sysctl_param, "I", "GPU die C where the floor rises");
	SYSCTL_ADD_PROC(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "gpu_full",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, 1,
	    asmc_fanpol_sysctl_param, "I", "GPU die C for the top floor");
	SYSCTL_ADD_PROC(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "cpu_start",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, 2,
	    asmc_fanpol_sysctl_param, "I", "CPU C where the floor rises");
	SYSCTL_ADD_PROC(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "cpu_full",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, 3,
	    asmc_fanpol_sysctl_param, "I", "CPU C for the top floor");
	SYSCTL_ADD_PROC(ctx, SYSCTL_CHILDREN(node), OID_AUTO, "top",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, dev, 4,
	    asmc_fanpol_sysctl_param, "I", "Highest floor written, rpm");

	sc->sc_fanpol_shutdown_tag = EVENTHANDLER_REGISTER(shutdown_pre_sync,
	    asmc_fanpol_shutdown, dev, SHUTDOWN_PRI_FIRST);

	device_printf(dev, "fan %d floor policy on (firmware minimum %d rpm)\n",
	    m->fan, m->fwmin);
	sx_xlock(&sc->sc_fanpol_sx);
	asmc_fanpol_start(dev);
	sx_xunlock(&sc->sc_fanpol_sx);
}

void
asmc_fanpol_detach(device_t dev)
{
	struct asmc_softc *sc = device_get_softc(dev);

	if (sc->sc_fanpol_model == NULL)
		return;
	if (sc->sc_fanpol_shutdown_tag != NULL) {
		EVENTHANDLER_DEREGISTER(shutdown_pre_sync,
		    sc->sc_fanpol_shutdown_tag);
		sc->sc_fanpol_shutdown_tag = NULL;
	}
	asmc_fanpol_stop(dev);
	sx_destroy(&sc->sc_fanpol_sx);
	sc->sc_fanpol_model = NULL;
}

void
asmc_fanpol_suspend(device_t dev)
{
	struct asmc_softc *sc = device_get_softc(dev);

	if (sc->sc_fanpol_model != NULL && sc->sc_fanpol_enabled)
		asmc_fanpol_stop(dev);
}

void
asmc_fanpol_resume(device_t dev)
{
	struct asmc_softc *sc = device_get_softc(dev);

	if (sc->sc_fanpol_model == NULL || !sc->sc_fanpol_enabled)
		return;
	sx_xlock(&sc->sc_fanpol_sx);
	asmc_fanpol_start(dev);
	sx_xunlock(&sc->sc_fanpol_sx);
}
