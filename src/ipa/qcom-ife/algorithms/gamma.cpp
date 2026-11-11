/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Akisaira
 *
 * Qualcomm IFE gamma curves
 */

#include "gamma.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "libcamera/internal/value_node.h"

/**
 * \file gamma.h
 */

namespace libcamera {

namespace ipa::qcom_ife::algorithms {

/**
 * \class Gamma
 * \brief Qualcomm IFE gamma curves
 *
 * The algorithm applies a power curve with the \a gamma value of the tuning
 * data, 2.2 by default, to the red, green and blue channels. The Gamma control
 * changes the value. The curves are written to the first parameters buffer
 * and again only when the value changes, as the driver loads them into the
 * inactive lookup table banks and switches banks each time.
 */

LOG_DEFINE_CATEGORY(QcomIfeGamma)

static constexpr float kDefaultGamma = 2.2f;
static constexpr float kMinGamma = 0.1f;
static constexpr float kMaxGamma = 10.0f;

/*
 * The nodes are evenly spaced over the input range and go up to 1023. The
 * last node may be 1024, so that the last segment reaches full scale.
 */
static constexpr unsigned int kCurveScale = 1024;
static constexpr unsigned int kNodeMax = 1023;

/* The hardware stores the step between two nodes as a signed 10 bit value. */
static constexpr unsigned int kMaxStep = 511;

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Gamma::init(IPAContext &context, const ValueNode &tuningData)
{
	defaultGamma_ = tuningData["gamma"].get<double>(kDefaultGamma);
	if (defaultGamma_ < kMinGamma || defaultGamma_ > kMaxGamma) {
		LOG(QcomIfeGamma, Error) << "Invalid gamma " << defaultGamma_;
		return -EINVAL;
	}

	context.ctrlMap[&controls::Gamma] =
		ControlInfo(kMinGamma, kMaxGamma, static_cast<float>(defaultGamma_));

	return 0;
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int Gamma::configure(IPAContext &context,
		     [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	context.activeState.gamma.gamma = defaultGamma_;
	appliedGamma_ = 0.0;

	return 0;
}

/**
 * \copydoc libcamera::ipa::Algorithm::queueRequest
 */
void Gamma::queueRequest(IPAContext &context,
			 [[maybe_unused]] const uint32_t frame,
			 IPAFrameContext &frameContext,
			 const ControlList &controls)
{
	const auto &gamma = controls.get(controls::Gamma);
	if (gamma) {
		context.activeState.gamma.gamma = std::clamp(*gamma, kMinGamma, kMaxGamma);
		LOG(QcomIfeGamma, Debug)
			<< "Set gamma to " << context.activeState.gamma.gamma;
	}

	frameContext.gamma.gamma = context.activeState.gamma.gamma;
}

/**
 * \copydoc libcamera::ipa::Algorithm::prepare
 */
void Gamma::prepare(IPAContext &context,
		    [[maybe_unused]] const uint32_t frame,
		    IPAFrameContext &frameContext,
		    QcomIfeParams *params)
{
	const double gamma = frameContext.gamma.gamma;

	if (!context.activeState.initialParams && gamma == appliedGamma_)
		return;

	auto block = params->block<QcomIfeBlocks::Gamma>();
	block.setEnabled(true);

	unsigned int previous = 0;
	for (unsigned int i = 0; i < IFE17X_GAMMA_NODES; i++) {
		const double x = static_cast<double>(i) / (IFE17X_GAMMA_NODES - 1);
		unsigned int y = static_cast<unsigned int>(
			std::lround(std::pow(x, 1.0 / gamma) * kCurveScale));

		if (i < IFE17X_GAMMA_NODES - 1)
			y = std::min(y, kNodeMax);
		y = std::min(y, previous + kMaxStep);

		for (unsigned int c = 0; c < 3; c++)
			block->curve[c][i] = y;

		previous = y;
	}

	appliedGamma_ = gamma;

	LOG(QcomIfeGamma, Debug) << "Writing gamma curves for gamma " << gamma;
}

/**
 * \copydoc libcamera::ipa::Algorithm::process
 */
void Gamma::process([[maybe_unused]] IPAContext &context,
		    [[maybe_unused]] const uint32_t frame,
		    IPAFrameContext &frameContext,
		    [[maybe_unused]] const ife17x_stats_buffer *stats,
		    ControlList &metadata)
{
	metadata.set(controls::Gamma, static_cast<float>(frameContext.gamma.gamma));
}

REGISTER_IPA_ALGORITHM(Gamma, "Gamma")

} /* namespace ipa::qcom_ife::algorithms */

} /* namespace libcamera */
