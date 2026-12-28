.. SPDX-License-Identifier: GPL-2.0

==============
QSEECOM Driver
==============

The QSEECOM driver gives user space access to trusted applications of the
Qualcomm Secure Execution Environment (QSEE) that use the QSEECOM interface.
Such an application is identified by a name and gets a command as an opaque
request buffer with an opaque response buffer.

Newer applications use the object based smcinvoke interface instead, which is
served by the QTEE driver (:doc:`qtee`). A platform can have applications of
both kinds. Both drivers have their own devices, which can be told apart by
``impl_id``: this driver reports ``TEE_IMPL_ID_QSEECOM``.

Devices
=======

``/dev/teeX``
  Sessions to applications and their commands.

``/dev/teeprivX``
  Loading of applications and the supplicant. Requires ``CAP_SYS_ADMIN``.

The driver does not know the protocols of the applications and cannot check what
a command does. Whoever can open ``/dev/teeX`` can send any command to any
application, including those of the boot chain such as keymaster, some of which
make permanent changes. Only the service that needs the device should have
access to it.

Applications
============

``TEE_IOC_OPEN_SESSION`` takes the name as the only parameter, a
``MEMREF_INPUT`` with a NUL terminated string. The UUID has to be zero.

On ``/dev/teeprivX`` this loads the application, unless it is loaded already:
``<name>.mdt`` and its segments ``<name>.bNN`` are requested as firmware files.
Only the split form is supported, and only 32-bit images. These need the services
library of the secure world. The driver loads it from ``cmnlib.mdt`` before the
first application, in case the bootloader has not done so.

On ``/dev/teeX`` the application has to be loaded already, by the above or by
the boot chain.

An application loaded by the driver is unloaded when its last session is closed,
on either device.

Commands
========

``TEE_IOC_INVOKE`` takes these parameters, ``func`` has to be zero:

=====  ================  ====================================================
param  type              meaning
=====  ================  ====================================================
0      MEMREF_INPUT      request
1      MEMREF_OUTPUT     response, or MEMREF_INOUT if the application expects
                         data in the response buffer
2      VALUE_INPUT       a: offset of an address in the request, b: its width
                         in bytes, 4 or 8
3      MEMREF_INOUT      buffer for this address
=====  ================  ====================================================

Parameters 2 and 3 are optional and can be repeated up to four times. The driver
writes the physical address of the buffer into the request.

All buffers have to be allocated with ``TEE_IOC_SHM_ALLOC``. The secure world
works on copies, which are written back after the command. The size of the
response is not known to the driver, memref sizes are returned unchanged. The
status of the application is part of its response.

Listeners
=========

An application that needs a service of the normal world, for example access to
files or to replay protected storage, is suspended while a listener handles its
request. Listeners are implemented by a supplicant in user space.

The supplicant registers each listener with ``TEE_IOC_OPEN_SESSION`` on
``/dev/teeprivX``:

=====  ================  ====================================================
param  type              meaning
=====  ================  ====================================================
0      VALUE_INPUT       a: listener ID
1      MEMREF_INOUT      buffer for requests and replies, a whole allocation
                         with a multiple of 4 KiB
=====  ================  ====================================================

All listeners have to be registered on the same file descriptor. While one has
listeners, others get ``EBUSY``.

``TEE_IOC_SUPPL_RECV`` needs room for two parameters. It returns the listener ID
in ``func`` and:

=====  ================  ====================================================
param  type              meaning
=====  ================  ====================================================
0      VALUE_INPUT       a: number of the request
1      MEMREF_INOUT      buffer of the listener with the request
=====  ================  ====================================================

``TEE_IOC_SUPPL_SEND`` answers it, with the reply in the same buffer. ``ret`` is
zero on success. The only parameter is a ``VALUE_OUTPUT`` with the number of the
request in ``a``. The supplicant must not report success without a valid reply:
applications have been seen to hang in the secure world on that.

A request that is not answered within 10 seconds fails, a later answer gets
``ESTALE``. Further requests fail immediately until the supplicant calls
``TEE_IOC_SUPPL_RECV`` again. Commands of all QSEECOM users wait while a request
is handled.
