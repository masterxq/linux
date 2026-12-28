// SPDX-License-Identifier: GPL-2.0-only
/*
 * TEE driver for Qualcomm QSEE applications behind the QSEECOM interface
 *
 * Copyright (C) 2026 Dawid Wróbel <me@dawidwrobel.com>
 *
 * QSEECOM applications are identified by a name and take a command as an
 * opaque request buffer with an opaque response buffer. See
 * Documentation/tee/qseecom.rst for the mapping to the TEE user space API.
 *
 * Lock order: qseecom_tee.apps_lock or qseecom_tee_context.mutex, then the
 * QSEECOM call lock of the SCM driver, then qseecom_tee_supp.mutex.
 */

#include <linux/capability.h>
#include <linux/cleanup.h>
#include <linux/err.h>
#include <linux/firmware.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/tee_core.h>
#include <linux/unaligned.h>
#include <linux/wait.h>

#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/soc/qcom/mdt_loader.h>

#define QSEECOM_TEE_MAX_APP_NAME	64

/* The secure world wants images at a 4 MiB aligned physical address. */
#define QSEECOM_TEE_IMAGE_ALIGN		SZ_4M
#define QSEECOM_TEE_MAX_IMAGE		SZ_16M

/* Limit for all buffers of one command, and for the pool they come from */
#define QSEECOM_TEE_MAX_XFER		SZ_16M
#define QSEECOM_TEE_POOL_MAX		SZ_32M

/* Buffers whose address can be patched into one request */
#define QSEECOM_TEE_MAX_PATCH		4

/*
 * Time for the supplicant to answer a listener request. The application stays
 * suspended and all other QSEECOM users wait meanwhile.
 */
#define QSEECOM_TEE_SUPP_TIMEOUT	(10 * HZ)

/**
 * struct qseecom_tee_supp - State of the supplicant.
 * @mutex:   Protects the fields below.
 * @wq:      For the supplicant to wait for requests, and for requests to wait
 *           for the answer.
 * @ctx:     Context that registered the listeners and serves them.
 * @req:     Listener with an outstanding request. QSEECOM calls are serialized,
 *           so there is at most one.
 * @gen:     Number of the current request, to tell late answers from valid ones.
 * @pending: The supplicant has not yet received @req.
 * @done:    @req has been answered with @status.
 * @status:  Answer to @req.
 * @stalled: A request timed out and the supplicant did not come back since.
 */
struct qseecom_tee_supp {
	struct mutex mutex;
	wait_queue_head_t wq;
	struct tee_context *ctx;
	struct qseecom_tee_listener *req;
	u64 gen;
	bool pending;
	bool done;
	int status;
	bool stalled;
};

/**
 * struct qseecom_tee - Driver instance.
 * @dev:         Underlying device.
 * @teedev:      Client device, /dev/teeX.
 * @supp_teedev: Supplicant device, /dev/teeprivX.
 * @shm_pool:    Memory shared with user space, never seen by the secure world.
 * @tz_pool:     Memory shared with the secure world, never mapped to user space.
 * @supp:        State of the supplicant.
 * @apps_lock:   Protects the fields below, serializes loading and unloading.
 * @apps:        Applications loaded by this driver.
 * @services_ok: The services library for 32-bit applications is loaded.
 */
struct qseecom_tee {
	struct device *dev;
	struct tee_device *teedev;
	struct tee_device *supp_teedev;
	struct tee_shm_pool *shm_pool;
	struct qcom_tzmem_pool *tz_pool;
	struct qseecom_tee_supp supp;
	struct mutex apps_lock;
	struct list_head apps;
	bool services_ok;
};

/**
 * struct qseecom_tee_app - An application loaded by this driver.
 * @node:   Entry in &struct qseecom_tee.apps.
 * @app_id: ID assigned by the secure world.
 * @users:  Number of sessions. The application is unloaded with the last one.
 * @name:   Name, also of the firmware file.
 *
 * The secure world only looks up applications loaded by the boot chain.
 */
struct qseecom_tee_app {
	struct list_head node;
	u32 app_id;
	unsigned int users;
	char name[QSEECOM_TEE_MAX_APP_NAME];
};

/**
 * struct qseecom_tee_listener - A listener service of the supplicant.
 * @scm:  Registration with the SCM driver.
 * @node: Entry in &struct qseecom_tee_context.retired.
 * @qtee: Driver instance.
 * @ctx:  Context that registered it.
 * @shm:  Buffer shared with the supplicant.
 * @buf:  Buffer shared with the secure world, of the same size.
 */
struct qseecom_tee_listener {
	struct qcom_scm_qseecom_listener scm;
	struct list_head node;
	struct qseecom_tee *qtee;
	struct tee_context *ctx;
	struct tee_shm *shm;
	void *buf;
};

/**
 * struct qseecom_tee_session - A session of a context.
 * @node:     Entry in &struct qseecom_tee_context.sessions.
 * @id:       ID for user space.
 * @app_id:   Application, unless this is a listener.
 * @app:      Reference to it, NULL if it was loaded by the boot chain.
 * @listener: Listener, if this is one.
 */
struct qseecom_tee_session {
	struct list_head node;
	u32 id;
	u32 app_id;
	struct qseecom_tee_app *app;
	struct qseecom_tee_listener *listener;
};

/**
 * struct qseecom_tee_context - Data of a TEE context.
 * @qtee:     Driver instance.
 * @mutex:    Protects the fields below. Held while a command runs, which keeps
 *            its session.
 * @sessions: Open sessions.
 * @retired:  Closed listeners. A concurrent TEE_IOC_SUPPL_RECV may still use
 *            the shared buffer, so they are freed when the file is closed.
 * @last_id:  Last session ID.
 */
struct qseecom_tee_context {
	struct qseecom_tee *qtee;
	struct mutex mutex;
	struct list_head sessions;
	struct list_head retired;
	u32 last_id;
};

/*
 * Memory shared with user space: ordinary cacheable pages. TZ memory cannot be
 * used, it is mapped non-cacheable in the kernel and user space would get a
 * cacheable alias. All data is copied between the two.
 */

static int qseecom_tee_pool_alloc(struct tee_shm_pool *pool,
				  struct tee_shm *shm, size_t size, size_t align)
{
	int ret;

	/* The page allocator warns about impossible sizes. */
	if (get_order(size) > MAX_PAGE_ORDER)
		return -ENOMEM;

	ret = tee_dyn_shm_alloc_helper(shm, size, align, NULL);
	if (ret)
		return ret;

	/* The memory is not registered with the secure world. */
	shm->flags &= ~TEE_SHM_DYNAMIC;

	return 0;
}

static void qseecom_tee_pool_free(struct tee_shm_pool *pool, struct tee_shm *shm)
{
	tee_dyn_shm_free_helper(shm, NULL);
}

static void qseecom_tee_pool_destroy(struct tee_shm_pool *pool)
{
	kfree(pool);
}

static const struct tee_shm_pool_ops qseecom_tee_pool_ops = {
	.alloc = qseecom_tee_pool_alloc,
	.free = qseecom_tee_pool_free,
	.destroy_pool = qseecom_tee_pool_destroy,
};

/* Check the type of a memref and that its buffer is from the pool above. */
static void *qseecom_tee_memref(struct tee_param *param, u32 type)
{
	u32 attr = param->attr & TEE_IOCTL_PARAM_ATTR_TYPE_MASK;
	struct tee_shm *shm = param->u.memref.shm;

	if (attr != type && attr != TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INOUT)
		return ERR_PTR(-EINVAL);

	if (!shm || !(shm->flags & TEE_SHM_POOL) || !param->u.memref.size)
		return ERR_PTR(-EINVAL);

	if (size_add(param->u.memref.shm_offs, param->u.memref.size) >
	    tee_shm_get_size(shm))
		return ERR_PTR(-EINVAL);

	return tee_shm_get_va(shm, param->u.memref.shm_offs);
}

static bool qseecom_tee_is_value_input(struct tee_param *param)
{
	return (param->attr & TEE_IOCTL_PARAM_ATTR_TYPE_MASK) ==
	       TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_INPUT;
}

/* Applications */

static struct qseecom_tee_app *qseecom_tee_app_get(struct qseecom_tee *qtee,
						   const char *name)
{
	struct qseecom_tee_app *app;

	lockdep_assert_held(&qtee->apps_lock);

	list_for_each_entry(app, &qtee->apps, node) {
		if (!strcmp(app->name, name)) {
			app->users++;
			return app;
		}
	}

	return NULL;
}

static void qseecom_tee_app_put(struct qseecom_tee *qtee,
				struct qseecom_tee_app *app)
{
	int ret;

	if (!app)
		return;

	guard(mutex)(&qtee->apps_lock);

	if (--app->users)
		return;

	ret = qcom_scm_qseecom_app_shutdown(app->app_id);
	if (ret) {
		/* Keep it in the list, so that it can be opened again. */
		dev_err(qtee->dev, "failed to unload '%s': %d\n", app->name, ret);
		return;
	}

	list_del(&app->node);
	kfree(app);
}

/* Copy an application name. It becomes part of a firmware file name. */
static int qseecom_tee_get_app_name(struct tee_param *param,
				    char name[QSEECOM_TEE_MAX_APP_NAME])
{
	size_t size = param->u.memref.size;
	void *va;

	va = qseecom_tee_memref(param, TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INPUT);
	if (IS_ERR(va))
		return PTR_ERR(va);

	if (size > QSEECOM_TEE_MAX_APP_NAME)
		return -EINVAL;

	/* User space can change the buffer: copy first, then check. */
	memcpy(name, va, size);
	if (!memchr(name, 0, size) || !name[0] || name[0] == '.' ||
	    strchr(name, '/'))
		return -EINVAL;

	return 0;
}

/* Hand an image to the secure world, the services library if @app_id is NULL. */
static int qseecom_tee_load_image(struct qseecom_tee *qtee,
				  const struct firmware *mdt, const char *mdt_name,
				  u32 *app_id)
{
	struct qcom_tzmem_pool_config pool_config = {
		.policy = QCOM_TZMEM_POLICY_STATIC,
	};
	struct qcom_tzmem_pool *pool;
	phys_addr_t phys;
	void *buf, *img;
	ssize_t len;
	int ret;

	len = qcom_mdt_get_image_size(mdt);
	if (len < 0)
		return len;
	if (len > QSEECOM_TEE_MAX_IMAGE)
		return -EFBIG;

	/*
	 * Images take megabytes and are only needed for a moment, and pools do
	 * not shrink, so use a separate one. There is no way to ask for the
	 * alignment, so allocate enough to align in the buffer. This is more
	 * than the page allocator can provide and comes from CMA.
	 */
	pool_config.initial_size = PAGE_ALIGN(len) + QSEECOM_TEE_IMAGE_ALIGN;
	pool_config.max_size = pool_config.initial_size;
	pool = qcom_tzmem_pool_new(&pool_config);
	if (IS_ERR(pool))
		return PTR_ERR(pool);

	buf = qcom_tzmem_alloc(pool, pool_config.initial_size, GFP_KERNEL);
	if (!buf) {
		ret = -ENOMEM;
		goto free_pool;
	}

	phys = qcom_tzmem_to_phys(buf);
	img = buf + (ALIGN(phys, QSEECOM_TEE_IMAGE_ALIGN) - phys);

	len = qcom_mdt_read_image(qtee->dev, mdt, mdt_name, img, len);
	if (len < 0)
		ret = len;
	else if (app_id)
		ret = qcom_scm_qseecom_app_load(img, mdt->size, len, app_id);
	else
		ret = qcom_scm_qseecom_services_load(img, mdt->size, len);

	qcom_tzmem_free(buf);
free_pool:
	qcom_tzmem_pool_free(pool);

	return ret;
}

/*
 * 32-bit applications need the services library "cmnlib". Not every bootloader
 * loads it, and there is no way to ask. If it is loaded already the secure
 * world rejects it, so a failure is not an error here: without the library the
 * application fails to load.
 */
static void qseecom_tee_load_services(struct qseecom_tee *qtee)
{
	const char *name = "cmnlib.mdt";
	const struct firmware *mdt;
	int ret;

	lockdep_assert_held(&qtee->apps_lock);

	if (qtee->services_ok)
		return;

	ret = firmware_request_nowarn(&mdt, name, qtee->dev);
	if (ret) {
		dev_info(qtee->dev, "%s not available: %d\n", name, ret);
		return;
	}

	ret = qseecom_tee_load_image(qtee, mdt, name, NULL);
	release_firmware(mdt);
	if (ret) {
		dev_info(qtee->dev, "%s not accepted, probably loaded already: %d\n",
			 name, ret);
		return;
	}

	dev_info(qtee->dev, "loaded %s\n", name);
	qtee->services_ok = true;
}

/* Load an application from the firmware directory, or get a loaded one. */
static struct qseecom_tee_app *qseecom_tee_app_load(struct qseecom_tee *qtee,
						    const char *name)
{
	char mdt_name[QSEECOM_TEE_MAX_APP_NAME + sizeof(".mdt")];
	const struct firmware *mdt;
	struct qseecom_tee_app *app;
	int ret;

	guard(mutex)(&qtee->apps_lock);

	app = qseecom_tee_app_get(qtee, name);
	if (app)
		return app;

	app = kzalloc_obj(*app);
	if (!app)
		return ERR_PTR(-ENOMEM);

	app->users = 1;
	strscpy(app->name, name);

	snprintf(mdt_name, sizeof(mdt_name), "%s.mdt", name);
	ret = request_firmware(&mdt, mdt_name, qtee->dev);
	if (ret)
		goto free_app;

	/* Only 32-bit images are supported, see qcom_mdt_get_image_size(). */
	qseecom_tee_load_services(qtee);

	ret = qseecom_tee_load_image(qtee, mdt, mdt_name, &app->app_id);
	release_firmware(mdt);
	if (ret) {
		dev_err(qtee->dev, "failed to load '%s': %d\n", name, ret);
		goto free_app;
	}

	/* This proves that the library is loaded, by whomever. */
	qtee->services_ok = true;

	dev_info(qtee->dev, "loaded '%s' as app %u\n", name, app->app_id);
	list_add_tail(&app->node, &qtee->apps);

	return app;

free_app:
	kfree(app);

	return ERR_PTR(ret);
}

/* Contexts and sessions */

static int qseecom_tee_open(struct tee_context *ctx)
{
	struct qseecom_tee_context *ctxdata;

	ctxdata = kzalloc_obj(*ctxdata);
	if (!ctxdata)
		return -ENOMEM;

	ctxdata->qtee = tee_get_drvdata(ctx->teedev);
	mutex_init(&ctxdata->mutex);
	INIT_LIST_HEAD(&ctxdata->sessions);
	INIT_LIST_HEAD(&ctxdata->retired);
	ctx->data = ctxdata;

	return 0;
}

static void qseecom_tee_release(struct tee_context *ctx)
{
	struct qseecom_tee_context *ctxdata = ctx->data;
	struct qseecom_tee_session *sess, *tmp;

	list_for_each_entry_safe(sess, tmp, &ctxdata->sessions, node) {
		qseecom_tee_app_put(ctxdata->qtee, sess->app);
		kfree(sess);
	}

	mutex_destroy(&ctxdata->mutex);
	kfree(ctxdata);
}

static struct qseecom_tee_session *
qseecom_tee_session_find(struct qseecom_tee_context *ctxdata, u32 id)
{
	struct qseecom_tee_session *sess;

	lockdep_assert_held(&ctxdata->mutex);

	list_for_each_entry(sess, &ctxdata->sessions, node) {
		if (sess->id == id)
			return sess;
	}

	return NULL;
}

static int qseecom_tee_session_add(struct qseecom_tee_context *ctxdata,
				   struct qseecom_tee_session *sess)
{
	guard(mutex)(&ctxdata->mutex);

	/* IDs are not reused, so that a stale one never finds a session. */
	if (ctxdata->last_id == U32_MAX)
		return -EOVERFLOW;

	sess->id = ++ctxdata->last_id;
	list_add_tail(&sess->node, &ctxdata->sessions);

	return 0;
}

static struct qseecom_tee_session *
qseecom_tee_session_remove(struct qseecom_tee_context *ctxdata, u32 id)
{
	struct qseecom_tee_session *sess;

	guard(mutex)(&ctxdata->mutex);

	sess = qseecom_tee_session_find(ctxdata, id);
	if (sess)
		list_del(&sess->node);

	return sess;
}

/* Open a session to an application, load it if requested. */
static int qseecom_tee_open_app(struct tee_context *ctx,
				struct tee_ioctl_open_session_arg *arg,
				struct tee_param *param, bool load)
{
	struct qseecom_tee_context *ctxdata = ctx->data;
	struct qseecom_tee *qtee = ctxdata->qtee;
	char name[QSEECOM_TEE_MAX_APP_NAME];
	struct qseecom_tee_session *sess;
	int ret;

	/* Applications have no UUID. */
	if (memchr_inv(arg->uuid, 0, sizeof(arg->uuid)) || arg->num_params != 1)
		return -EINVAL;

	ret = qseecom_tee_get_app_name(&param[0], name);
	if (ret)
		return ret;

	sess = kzalloc_obj(*sess);
	if (!sess)
		return -ENOMEM;

	if (load) {
		sess->app = qseecom_tee_app_load(qtee, name);
		if (IS_ERR(sess->app)) {
			ret = PTR_ERR(sess->app);
			goto free_sess;
		}
	} else {
		scoped_guard(mutex, &qtee->apps_lock)
			sess->app = qseecom_tee_app_get(qtee, name);
	}

	if (sess->app) {
		sess->app_id = sess->app->app_id;
	} else {
		ret = qcom_scm_qseecom_app_get_id(name, &sess->app_id);
		if (ret)
			goto free_sess;
	}

	ret = qseecom_tee_session_add(ctxdata, sess);
	if (ret)
		goto put_app;

	arg->session = sess->id;
	arg->ret = 0;
	arg->ret_origin = 0;

	return 0;

put_app:
	qseecom_tee_app_put(qtee, sess->app);
free_sess:
	kfree(sess);

	return ret;
}

static int qseecom_tee_open_session(struct tee_context *ctx,
				    struct tee_ioctl_open_session_arg *arg,
				    struct tee_param *param)
{
	return qseecom_tee_open_app(ctx, arg, param, false);
}

static int qseecom_tee_close_session(struct tee_context *ctx, u32 session)
{
	struct qseecom_tee_context *ctxdata = ctx->data;
	struct qseecom_tee_session *sess;

	sess = qseecom_tee_session_remove(ctxdata, session);
	if (!sess)
		return -EINVAL;

	qseecom_tee_app_put(ctxdata->qtee, sess->app);
	kfree(sess);

	return 0;
}

/* Commands */

/*
 * Parameters are the request, the response, and up to QSEECOM_TEE_MAX_PATCH
 * pairs of a value and a buffer. The value gives the offset (a) and width (b)
 * of a field in the request that takes the physical address of the buffer.
 *
 * The secure world gets copies in memory that is not accessible to user space:
 * the request and the response right behind it, then each buffer on its own
 * pages.
 */
static int qseecom_tee_invoke_func(struct tee_context *ctx,
				   struct tee_ioctl_invoke_arg *arg,
				   struct tee_param *param)
{
	void *va[2 + 2 * QSEECOM_TEE_MAX_PATCH] = {};
	struct qseecom_tee_context *ctxdata = ctx->data;
	struct qseecom_tee_session *sess;
	size_t req_size, rsp_size, size, offset;
	unsigned int i;
	void *buf;
	int ret;

	if (arg->func || arg->num_params < 2 || arg->num_params > ARRAY_SIZE(va) ||
	    arg->num_params % 2)
		return -EINVAL;

	va[0] = qseecom_tee_memref(&param[0], TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INPUT);
	if (IS_ERR(va[0]))
		return PTR_ERR(va[0]);

	va[1] = qseecom_tee_memref(&param[1], TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_OUTPUT);
	if (IS_ERR(va[1]))
		return PTR_ERR(va[1]);

	req_size = param[0].u.memref.size;
	rsp_size = param[1].u.memref.size;
	size = PAGE_ALIGN(req_size + rsp_size);

	for (i = 2; i < arg->num_params; i += 2) {
		u64 width = param[i].u.value.b;

		if (!qseecom_tee_is_value_input(&param[i]) ||
		    (width != sizeof(u32) && width != sizeof(u64)) ||
		    req_size < width || param[i].u.value.a > req_size - width)
			return -EINVAL;

		va[i + 1] = qseecom_tee_memref(&param[i + 1],
					       TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INOUT);
		if (IS_ERR(va[i + 1]))
			return PTR_ERR(va[i + 1]);

		size += PAGE_ALIGN(param[i + 1].u.memref.size);
	}

	if (size > QSEECOM_TEE_MAX_XFER)
		return -E2BIG;

	guard(mutex)(&ctxdata->mutex);

	sess = qseecom_tee_session_find(ctxdata, arg->session);
	if (!sess)
		return -EINVAL;

	buf = qcom_tzmem_alloc(ctxdata->qtee->tz_pool, size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	memset(buf, 0, size);
	memcpy(buf, va[0], req_size);
	if ((param[1].attr & TEE_IOCTL_PARAM_ATTR_TYPE_MASK) ==
	    TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INOUT)
		memcpy(buf + req_size, va[1], rsp_size);

	offset = PAGE_ALIGN(req_size + rsp_size);
	for (i = 2; i < arg->num_params; i += 2) {
		phys_addr_t phys = qcom_tzmem_to_phys(buf + offset);
		void *field = buf + param[i].u.value.a;

		if (!phys) {
			ret = -EFAULT;
			goto free_buf;
		}

		if (param[i].u.value.b == sizeof(u64)) {
			put_unaligned_le64(phys, field);
		} else if (!upper_32_bits(phys)) {
			put_unaligned_le32(phys, field);
		} else {
			ret = -EOVERFLOW;
			goto free_buf;
		}

		memcpy(buf + offset, va[i + 1], param[i + 1].u.memref.size);
		offset += PAGE_ALIGN(param[i + 1].u.memref.size);
	}

	ret = qcom_scm_qseecom_app_send(sess->app_id, buf, req_size,
					buf + req_size, rsp_size);
	if (ret)
		goto free_buf;

	memcpy(va[1], buf + req_size, rsp_size);

	offset = PAGE_ALIGN(req_size + rsp_size);
	for (i = 2; i < arg->num_params; i += 2) {
		memcpy(va[i + 1], buf + offset, param[i + 1].u.memref.size);
		offset += PAGE_ALIGN(param[i + 1].u.memref.size);
	}

	/* The status of the application itself is part of its response. */
	arg->ret = 0;
	arg->ret_origin = 0;

free_buf:
	/* May contain credentials. */
	memzero_explicit(buf, size);
	qcom_tzmem_free(buf);

	return ret;
}

/* Listeners and supplicant */

/* Called by the SCM driver for a request, with the QSEECOM call lock held. */
static int qseecom_tee_listener_service(struct qcom_scm_qseecom_listener *scm)
{
	struct qseecom_tee_listener *listener =
		container_of(scm, struct qseecom_tee_listener, scm);
	struct qseecom_tee_supp *supp = &listener->qtee->supp;
	void *va = tee_shm_get_va(listener->shm, 0);
	int status;

	scoped_guard(mutex, &supp->mutex) {
		if (supp->ctx != listener->ctx || supp->stalled)
			return QSEECOM_LISTENER_FAILURE;

		memcpy(va, listener->buf, scm->sb_len);
		supp->req = listener;
		supp->gen++;
		supp->done = false;
		supp->status = QSEECOM_LISTENER_FAILURE;
		WRITE_ONCE(supp->pending, true);
	}

	wake_up_all(&supp->wq);

	/* Not interruptible: the application has to get an answer. */
	wait_event_timeout(supp->wq, READ_ONCE(supp->done),
			   QSEECOM_TEE_SUPP_TIMEOUT);

	scoped_guard(mutex, &supp->mutex) {
		if (!supp->done) {
			dev_warn(listener->qtee->dev,
				 "listener %u: supplicant does not answer\n",
				 scm->id);
			/* Do not wait again for each further request. */
			supp->stalled = true;
		}

		status = supp->status;
		if (status == QSEECOM_LISTENER_SUCCESS)
			memcpy(listener->buf, va, scm->sb_len);

		supp->req = NULL;
		WRITE_ONCE(supp->pending, false);
	}

	return status;
}

/* Fail the outstanding request, of @listener or of any if NULL. */
static void qseecom_tee_supp_abort(struct qseecom_tee_supp *supp,
				   struct qseecom_tee_listener *listener)
{
	lockdep_assert_held(&supp->mutex);

	if (!supp->req || supp->done || (listener && supp->req != listener))
		return;

	supp->status = QSEECOM_LISTENER_FAILURE;
	WRITE_ONCE(supp->pending, false);
	WRITE_ONCE(supp->done, true);
	wake_up_all(&supp->wq);
}

static int qseecom_tee_supp_recv(struct tee_context *ctx, u32 *func,
				 u32 *num_params, struct tee_param *param)
{
	struct qseecom_tee_context *ctxdata = ctx->data;
	struct qseecom_tee_supp *supp = &ctxdata->qtee->supp;
	bool valid = *num_params >= 2;
	unsigned int i;

	/* The TEE core leaves it to the driver to drop these references. */
	for (i = 0; i < *num_params; i++) {
		if (param[i].attr & TEE_IOCTL_PARAM_ATTR_TYPE_MASK)
			valid = false;
		if (tee_param_is_memref(&param[i]) && param[i].u.memref.shm)
			tee_shm_put(param[i].u.memref.shm);
	}

	if (!valid)
		return -EINVAL;

	while (true) {
		scoped_guard(mutex, &supp->mutex) {
			struct qseecom_tee_listener *listener = supp->req;

			if (supp->ctx != ctx)
				return -EINVAL;

			supp->stalled = false;

			if (supp->pending) {
				WRITE_ONCE(supp->pending, false);

				*func = listener->scm.id;
				*num_params = 2;

				param[0].attr = TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_INPUT;
				param[0].u.value.a = supp->gen;
				param[0].u.value.b = 0;
				param[0].u.value.c = 0;

				param[1].attr = TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INOUT;
				param[1].u.memref.shm = listener->shm;
				param[1].u.memref.shm_offs = 0;
				param[1].u.memref.size = listener->scm.sb_len;

				return 0;
			}
		}

		if (wait_event_interruptible(supp->wq, READ_ONCE(supp->pending)))
			return -ERESTARTSYS;
	}
}

static int qseecom_tee_supp_send(struct tee_context *ctx, u32 ret,
				 u32 num_params, struct tee_param *param)
{
	struct qseecom_tee_context *ctxdata = ctx->data;
	struct qseecom_tee_supp *supp = &ctxdata->qtee->supp;

	if (num_params != 1 ||
	    (param[0].attr & TEE_IOCTL_PARAM_ATTR_TYPE_MASK) !=
	    TEE_IOCTL_PARAM_ATTR_TYPE_VALUE_OUTPUT)
		return -EINVAL;

	guard(mutex)(&supp->mutex);

	if (supp->ctx != ctx)
		return -EINVAL;

	/* The request timed out, or was never received. */
	if (!supp->req || supp->pending || supp->done ||
	    param[0].u.value.a != supp->gen)
		return -ESTALE;

	supp->status = ret ? QSEECOM_LISTENER_FAILURE : QSEECOM_LISTENER_SUCCESS;
	WRITE_ONCE(supp->done, true);
	wake_up_all(&supp->wq);

	return 0;
}

static void qseecom_tee_listener_close(struct qseecom_tee_context *ctxdata,
				       struct qseecom_tee_listener *listener)
{
	struct qseecom_tee_supp *supp = &ctxdata->qtee->supp;
	int ret;

	/* Unregistering waits for the running command. */
	scoped_guard(mutex, &supp->mutex)
		qseecom_tee_supp_abort(supp, listener);

	ret = qcom_scm_qseecom_listener_unregister(&listener->scm);
	if (ret) {
		/*
		 * The secure world can still use it, so it is leaked with its
		 * buffers. This also keeps the module from being unloaded.
		 */
		dev_err(ctxdata->qtee->dev, "listener %u stays registered: %d\n",
			listener->scm.id, ret);
		return;
	}

	qcom_tzmem_free(listener->buf);
	guard(mutex)(&ctxdata->mutex);
	list_add_tail(&listener->node, &ctxdata->retired);
}

static int qseecom_tee_listener_open(struct tee_context *ctx,
				     struct tee_ioctl_open_session_arg *arg,
				     struct tee_param *param)
{
	struct qseecom_tee_context *ctxdata = ctx->data;
	struct qseecom_tee *qtee = ctxdata->qtee;
	struct qseecom_tee_listener *listener;
	struct qseecom_tee_session *sess;
	void *va;
	int ret;

	if (memchr_inv(arg->uuid, 0, sizeof(arg->uuid)) || arg->num_params != 2 ||
	    param[0].u.value.a > U32_MAX)
		return -EINVAL;

	va = qseecom_tee_memref(&param[1], TEE_IOCTL_PARAM_ATTR_TYPE_MEMREF_INOUT);
	if (IS_ERR(va))
		return PTR_ERR(va);

	/* The secure world refuses other sizes. */
	if (param[1].u.memref.shm_offs || param[1].u.memref.size % SZ_4K)
		return -EINVAL;

	/* One context serves all listeners. */
	scoped_guard(mutex, &qtee->supp.mutex) {
		if (qtee->supp.ctx && qtee->supp.ctx != ctx)
			return -EBUSY;
		if (!qtee->supp.ctx)
			qtee->supp.stalled = false;
		qtee->supp.ctx = ctx;
	}

	sess = kzalloc_obj(*sess);
	listener = kzalloc_obj(*listener);
	if (!sess || !listener) {
		ret = -ENOMEM;
		goto free;
	}

	listener->shm = tee_shm_get_from_id(ctx, tee_shm_get_id(param[1].u.memref.shm));
	if (IS_ERR(listener->shm)) {
		ret = PTR_ERR(listener->shm);
		goto free;
	}

	listener->buf = qcom_tzmem_alloc(qtee->tz_pool, param[1].u.memref.size,
					 GFP_KERNEL);
	if (!listener->buf) {
		ret = -ENOMEM;
		goto put_shm;
	}

	memset(listener->buf, 0, param[1].u.memref.size);
	listener->qtee = qtee;
	listener->ctx = ctx;
	listener->scm.id = param[0].u.value.a;
	listener->scm.sb = listener->buf;
	listener->scm.sb_len = param[1].u.memref.size;
	listener->scm.service = qseecom_tee_listener_service;
	sess->listener = listener;

	ret = qcom_scm_qseecom_listener_register(&listener->scm);
	if (ret) {
		qcom_tzmem_free(listener->buf);
		goto put_shm;
	}

	ret = qseecom_tee_session_add(ctxdata, sess);
	if (ret) {
		qseecom_tee_listener_close(ctxdata, listener);
		kfree(sess);
		return ret;
	}

	arg->session = sess->id;
	arg->ret = 0;
	arg->ret_origin = 0;

	return 0;

put_shm:
	tee_shm_put(listener->shm);
free:
	kfree(listener);
	kfree(sess);

	return ret;
}

static int qseecom_tee_supp_open(struct tee_context *ctx)
{
	/* This device loads code into the secure world. */
	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;

	return qseecom_tee_open(ctx);
}

/*
 * Called when the file is closed. ->release() would never be called for a
 * context with listeners: they hold a reference to their buffer, which holds
 * one to the context.
 */
static void qseecom_tee_supp_close_context(struct tee_context *ctx)
{
	struct qseecom_tee_context *ctxdata = ctx->data;
	struct qseecom_tee_supp *supp = &ctxdata->qtee->supp;
	struct qseecom_tee_listener *listener, *next;
	struct qseecom_tee_session *sess, *tmp;

	scoped_guard(mutex, &supp->mutex) {
		if (supp->ctx == ctx) {
			supp->ctx = NULL;
			qseecom_tee_supp_abort(supp, NULL);
		}
	}

	/* No other user of the context is left. */
	list_for_each_entry_safe(sess, tmp, &ctxdata->sessions, node) {
		if (!sess->listener)
			continue;

		list_del(&sess->node);
		qseecom_tee_listener_close(ctxdata, sess->listener);
		kfree(sess);
	}

	list_for_each_entry_safe(listener, next, &ctxdata->retired, node) {
		list_del(&listener->node);
		tee_shm_put(listener->shm);
		kfree(listener);
	}
}

static int qseecom_tee_supp_open_session(struct tee_context *ctx,
					 struct tee_ioctl_open_session_arg *arg,
					 struct tee_param *param)
{
	if (arg->num_params && qseecom_tee_is_value_input(&param[0]))
		return qseecom_tee_listener_open(ctx, arg, param);

	return qseecom_tee_open_app(ctx, arg, param, true);
}

static int qseecom_tee_supp_close_session(struct tee_context *ctx, u32 session)
{
	struct qseecom_tee_context *ctxdata = ctx->data;
	struct qseecom_tee_session *sess;

	sess = qseecom_tee_session_remove(ctxdata, session);
	if (!sess)
		return -EINVAL;

	if (sess->listener)
		qseecom_tee_listener_close(ctxdata, sess->listener);
	else
		qseecom_tee_app_put(ctxdata->qtee, sess->app);
	kfree(sess);

	return 0;
}

/* Devices */

static void qseecom_tee_get_version(struct tee_device *teedev,
				    struct tee_ioctl_version_data *vers)
{
	*vers = (struct tee_ioctl_version_data) {
		.impl_id = TEE_IMPL_ID_QSEECOM,
	};
}

static const struct tee_driver_ops qseecom_tee_ops = {
	.get_version = qseecom_tee_get_version,
	.open = qseecom_tee_open,
	.release = qseecom_tee_release,
	.open_session = qseecom_tee_open_session,
	.close_session = qseecom_tee_close_session,
	.invoke_func = qseecom_tee_invoke_func,
};

static const struct tee_desc qseecom_tee_desc = {
	.name = "qseecom-clnt",
	.ops = &qseecom_tee_ops,
	.owner = THIS_MODULE,
};

static const struct tee_driver_ops qseecom_tee_supp_ops = {
	.get_version = qseecom_tee_get_version,
	.open = qseecom_tee_supp_open,
	.close_context = qseecom_tee_supp_close_context,
	.release = qseecom_tee_release,
	.open_session = qseecom_tee_supp_open_session,
	.close_session = qseecom_tee_supp_close_session,
	.supp_recv = qseecom_tee_supp_recv,
	.supp_send = qseecom_tee_supp_send,
};

static const struct tee_desc qseecom_tee_supp_desc = {
	.name = "qseecom-supp",
	.ops = &qseecom_tee_supp_ops,
	.owner = THIS_MODULE,
	.flags = TEE_DESC_PRIVILEGED,
};

static int qseecom_tee_probe(struct platform_device *pdev)
{
	const struct qcom_tzmem_pool_config pool_config = {
		.policy = QCOM_TZMEM_POLICY_ON_DEMAND,
		.max_size = QSEECOM_TEE_POOL_MAX,
	};
	struct device *dev = &pdev->dev;
	struct qseecom_tee *qtee;
	int ret;

	qtee = devm_kzalloc(dev, sizeof(*qtee), GFP_KERNEL);
	if (!qtee)
		return -ENOMEM;

	qtee->dev = dev;
	INIT_LIST_HEAD(&qtee->apps);
	init_waitqueue_head(&qtee->supp.wq);
	platform_set_drvdata(pdev, qtee);

	ret = devm_mutex_init(dev, &qtee->supp.mutex);
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &qtee->apps_lock);
	if (ret)
		return ret;

	qtee->tz_pool = devm_qcom_tzmem_pool_new(dev, &pool_config);
	if (IS_ERR(qtee->tz_pool))
		return PTR_ERR(qtee->tz_pool);

	qtee->shm_pool = kzalloc_obj(*qtee->shm_pool);
	if (!qtee->shm_pool)
		return -ENOMEM;
	qtee->shm_pool->ops = &qseecom_tee_pool_ops;

	qtee->teedev = tee_device_alloc(&qseecom_tee_desc, dev, qtee->shm_pool, qtee);
	if (IS_ERR(qtee->teedev)) {
		ret = PTR_ERR(qtee->teedev);
		goto free_shm_pool;
	}

	qtee->supp_teedev = tee_device_alloc(&qseecom_tee_supp_desc, dev,
					     qtee->shm_pool, qtee);
	if (IS_ERR(qtee->supp_teedev)) {
		ret = PTR_ERR(qtee->supp_teedev);
		goto unregister_teedev;
	}

	ret = tee_device_register(qtee->teedev);
	if (ret)
		goto unregister_supp_teedev;

	ret = tee_device_register(qtee->supp_teedev);
	if (ret)
		goto unregister_supp_teedev;

	return 0;

unregister_supp_teedev:
	tee_device_unregister(qtee->supp_teedev);
unregister_teedev:
	tee_device_unregister(qtee->teedev);
free_shm_pool:
	tee_shm_pool_free(qtee->shm_pool);

	return ret;
}

static void qseecom_tee_remove(struct platform_device *pdev)
{
	struct qseecom_tee *qtee = platform_get_drvdata(pdev);
	struct qseecom_tee_app *app, *tmp;

	/* These wait for all contexts to be closed. */
	tee_device_unregister(qtee->supp_teedev);
	tee_device_unregister(qtee->teedev);
	tee_shm_pool_free(qtee->shm_pool);

	/* Applications that could not be unloaded */
	list_for_each_entry_safe(app, tmp, &qtee->apps, node) {
		list_del(&app->node);
		kfree(app);
	}
}

static const struct platform_device_id qseecom_tee_ids[] = {
	{ .name = "qcom_qseecom_tee" },
	{ }
};
MODULE_DEVICE_TABLE(platform, qseecom_tee_ids);

static struct platform_driver qseecom_tee_driver = {
	.probe = qseecom_tee_probe,
	.remove = qseecom_tee_remove,
	.id_table = qseecom_tee_ids,
	.driver = {
		.name = "qcom_qseecom_tee",
	},
};
module_platform_driver(qseecom_tee_driver);

MODULE_AUTHOR("Dawid Wróbel <me@dawidwrobel.com>");
MODULE_DESCRIPTION("Qualcomm QSEECOM TEE driver");
MODULE_LICENSE("GPL");
