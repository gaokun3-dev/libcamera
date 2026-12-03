/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2020, Google Inc.
 *
 * Image Processing Algorithm interface for qcom-ife
 *
 * This file is auto-generated. Do not edit.
 */

#pragma once


#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <libcamera/base/flags.h>
#include <libcamera/base/signal.h>

#include <libcamera/controls.h>
#include <libcamera/framebuffer.h>
#include <libcamera/geometry.h>

#include <libcamera/ipa/core_ipa_interface.h>
#include <libcamera/ipa/ipa_interface.h>

namespace libcamera {

namespace ipa {

namespace qcom_ife {




enum class _QcomIfeCmd {
	Exit = 0,
	Init = 1,
	Start = 2,
	Stop = 3,
	ResetParams = 4,
	Configure = 5,
	MapBuffers = 6,
	UnmapBuffers = 7,
	QueueRequest = 8,
	FillParams = 9,
	ProcessStats = 10,
};

enum class _QcomIfeEventCmd {
	ParamsComputed = 1,
	StatsProcessed = 2,
	SetSensorControls = 3,
};


struct IPAConfigInfo
{
public:
#ifndef __DOXYGEN__
	IPAConfigInfo() = default;

	template<
		typename T1 = IPACameraSensorInfo,
		typename T2 = ControlInfoMap,
		typename T3 = Size,
		typename T4 = std::vector<libcamera::Point>,
		typename T5 = bool,
		typename T6 = uint32_t,
		typename T7 = uint32_t,
		std::enable_if_t<std::is_convertible_v<T1&&, IPACameraSensorInfo>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T2&&, ControlInfoMap>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T3&&, Size>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T4&&, std::vector<libcamera::Point>>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T5&&, bool>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T6&&, uint32_t>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T7&&, uint32_t>> * = nullptr
	>
	IPAConfigInfo(T1 &&_sensorInfo, T2 &&_sensorControls, T3 &&_pdPeriod, T4 &&_pdPixels, T5 &&_dualIfe, T6 &&_dualSplit, T7 &&_dualPad)
		: sensorInfo(std::forward<T1>(_sensorInfo))
		, sensorControls(std::forward<T2>(_sensorControls))
		, pdPeriod(std::forward<T3>(_pdPeriod))
		, pdPixels(std::forward<T4>(_pdPixels))
		, dualIfe(std::forward<T5>(_dualIfe))
		, dualSplit(std::forward<T6>(_dualSplit))
		, dualPad(std::forward<T7>(_dualPad))
	{
	}
#endif


	IPACameraSensorInfo sensorInfo;
	ControlInfoMap sensorControls;
	Size pdPeriod;
	std::vector<libcamera::Point> pdPixels;
	bool dualIfe{ 0 };
	uint32_t dualSplit{ 0 };
	uint32_t dualPad{ 0 };
};

struct StartResult
{
public:
#ifndef __DOXYGEN__
	StartResult() = default;

	template<
		typename T1 = int32_t,
		typename T2 = ControlList,
		std::enable_if_t<std::is_convertible_v<T1&&, int32_t>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T2&&, ControlList>> * = nullptr
	>
	StartResult(T1 &&_ret, T2 &&_sensorControls)
		: ret(std::forward<T1>(_ret))
		, sensorControls(std::forward<T2>(_sensorControls))
	{
	}
#endif


	int32_t ret{ 0 };
	ControlList sensorControls;
};

class IPAQcomIfeInterface : public IPAInterface
{
public:

	virtual int32_t init(
		const IPASettings &settings,
		const IPAConfigInfo &configInfo,
		ControlInfoMap *ipaControls) = 0;

	virtual void start(
		const ControlList &controls,
		StartResult *result) = 0;

	virtual void stop() = 0;

	virtual void resetParams() = 0;

	virtual int32_t configure(
		const IPAConfigInfo &configInfo,
		const uint8_t bayerOrder,
		ControlInfoMap *ipaControls) = 0;

	virtual void mapBuffers(
		const std::vector<libcamera::IPABuffer> &buffers,
		const bool readOnly) = 0;

	virtual void unmapBuffers(
		const std::vector<libcamera::IPABuffer> &buffers) = 0;

	virtual void queueRequest(
		const uint32_t request,
		const ControlList &reqControls) = 0;

	virtual void fillParams(
		const uint32_t request,
		const uint32_t bufferId) = 0;

	virtual void processStats(
		const uint32_t request,
		const uint32_t bufferId,
		const ControlList &sensorControls) = 0;

	Signal<uint32_t, uint32_t> paramsComputed;

	Signal<uint32_t, const ControlList &> statsProcessed;

	Signal<const ControlList &> setSensorControls;
};

} /* namespace qcom_ife */

} /* namespace ipa */

} /* namespace libcamera */