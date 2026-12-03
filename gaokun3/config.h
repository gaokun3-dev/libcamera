/* SPDX-License-Identifier: Apache-2.0 */
/*
 * config.h for the Soong build, replacing the one meson generates.
 *
 * The HAVE_* values are what meson detects for Android/bionic (NDK r27c).
 * Without them, src/libcamera/base/memfd.cpp builds its fallbacks for old
 * glibc, which clash with bionic ("F_ADD_SEALS macro redefined", "call to
 * 'memfd_create' is ambiguous").
 */
#pragma once

#define HAVE_BACKTRACE 1
#define HAVE_CLOSE_RANGE 1
#define HAVE_FILE_SEALS 1
#define HAVE_LOCALE_T 1
#define HAVE_MEMFD_CREATE 1
#define HAVE_POSIX_IOCTL 1

/*
 * HAVE_IPA_PUBKEY is not defined: the Soong build does not sign IPA modules,
 * so IPAManager::isSignatureValid() returns false. Android.bp defines
 * LIBCAMERA_IPA_TRUST_UNSIGNED so that they still run in-process. Signing them
 * in the Soong build would make that unnecessary.
 */

/* Install locations on the vendor partition. */
#define IPA_CONFIG_DIR       "/vendor/etc/libcamera/ipa"
#define IPA_MODULE_DIR       "/vendor/lib64/libcamera/ipa"
#define IPA_PROXY_DIR        "/vendor/lib64/libcamera/proxy"
#define LIBCAMERA_DATA_DIR   "/vendor/etc/libcamera"
#define LIBCAMERA_SYSCONF_DIR "/vendor/etc/libcamera"
