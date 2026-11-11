/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Ideas On Board
 * Copyright (C) 2026, Akisaira
 *
 * Qualcomm IFE Color Correction Matrix control algorithm
 */

#include "ccm.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

/**
 * \file ccm.h
 * \brief Qualcomm IFE CCM implementation
 */

namespace libcamera {

namespace ipa::qcom_ife::algorithms {

LOG_DEFINE_CATEGORY(QcomIfeCcm)

/**
 * \class Ccm
 * \brief Qualcomm IFE color correction matrix algorithm
 *
 * The matrix is interpolated by colour temperature from the tuning data with
 * the libipa CCM algorithm. The hardware applies it after the demosaic and the
 * white balance gains and before the gamma curves, on linear data.
 */

/* The output offsets are signed 11 bit values */
static constexpr int kMinOffset = -1024;
static constexpr int kMaxOffset = 1023;

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Ccm::init(IPAContext &context, const ValueNode &tuningData)
{
	return ccmAlgo_.init(tuningData, context.ctrlMap);
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int Ccm::configure(IPAContext &context,
		   [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	return ccmAlgo_.configure(context.activeState.ccm,
				  context.activeState.awb.automatic.colourTemperature);
}

/**
 * \copydoc libcamera::ipa::Algorithm::queueRequest
 */
void Ccm::queueRequest(IPAContext &context,
		       [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext,
		       const ControlList &controls)
{
	/* Nothing to do here, the ccm will be calculated in prepare() */
	if (frameContext.awb.autoEnabled)
		return;

	ccmAlgo_.queueRequest(context.activeState.ccm, frameContext.ccm, controls);
}

void Ccm::setParameters(QcomIfeParams *params, const IPAFrameContext &frameContext)
{
	auto config = params->block<QcomIfeBlocks::Ccm>();
	config.setEnabled(true);

	/*
	 * A non-zero shift adds fractional bits and narrows the range, so it
	 * cannot help a coefficient that overflows. The matrix is clamped to
	 * the range of the zero shift instead.
	 */
	const Matrix<float, 3, 3> &ccm = frameContext.ccm.ccm;
	for (unsigned int i = 0; i < 3; i++) {
		for (unsigned int j = 0; j < 3; j++) {
			const Q<5, 7> coeff(ccm[i][j]);
			config->coeff[i][j] = static_cast<int16_t>(std::lround(coeff.value() * 128));
		}
	}

	for (unsigned int i = 0; i < 3; i++)
		config->offset[i] = std::clamp<int>(frameContext.ccm.offsets[i][0],
						    kMinOffset, kMaxOffset);

	config->shift = 0;

	LOG(QcomIfeCcm, Debug) << "Setting ccm: " << ccm << " offsets: "
			       << frameContext.ccm.offsets;
}

/**
 * \copydoc libcamera::ipa::Algorithm::prepare
 */
void Ccm::prepare(IPAContext &context, const uint32_t frame,
		  IPAFrameContext &frameContext, QcomIfeParams *params)
{
	if (frameContext.awb.autoEnabled)
		ccmAlgo_.prepare(context.activeState.ccm, frameContext.ccm,
				 frame, frameContext.awb.colourTemperature);

	setParameters(params, frameContext);
}

/**
 * \copydoc libcamera::ipa::Algorithm::process
 */
void Ccm::process([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  [[maybe_unused]] const ife17x_stats_buffer *stats,
		  ControlList &metadata)
{
	ccmAlgo_.process(frameContext.ccm, metadata);
}

REGISTER_IPA_ALGORITHM(Ccm, "Ccm")

} /* namespace ipa::qcom_ife::algorithms */

} /* namespace libcamera */
