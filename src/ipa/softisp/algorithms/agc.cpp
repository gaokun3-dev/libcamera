/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Red Hat Inc.
 *
 * Exposure and gain
 */

#include "agc.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

#include <libipa/histogram.h>

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftIspExposure)

namespace ipa::softisp::algorithms {

namespace {

class AgcTraits : public AgcMeanLuminance::Traits
{
public:
	AgcTraits(const Histogram &yHist)
		: yHist_(yHist)
	{
	}

	double estimateLuminance(double gain) const override
	{
		/*
		 * \todo Improve by asking the weight of saturating and
		 * non-saturating bins directly from the histogram.
		 */
		double sum = 0;

		for (size_t i = 0; i < yHist_.bins(); i++)
			sum += std::min<double>(yHist_.bins(), i * gain) * yHist_[i];

		return sum / yHist_.total() / yHist_.bins();
	}

private:
	const Histogram &yHist_;
};

} /* namespace */

int Agc::init(IPAContext &context, const ValueNode &tuningData)
{
	return agc_.init(tuningData, context.camHelper.get(), {
		.sensorInfo = context.sensorInfo,
		.sensorControls = context.sensorControls,
		.ctrlMap = context.ctrlMap,
		.setsFrameLength = true,
	});
}

int Agc::configure(IPAContext &context, [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	lastStatsFrame_.reset();

	return agc_.configure(context.configuration.agc, context.activeState.agc, {
		.sensorInfo = context.sensorInfo,
		.sensorControls = context.sensorControls,
		.ctrlMap = context.ctrlMap,
		.setsFrameLength = true,
	});
}

void Agc::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	agc_.queueRequest(context.configuration.agc, context.activeState.agc, frameContext.agc, controls);
}

void Agc::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, [[maybe_unused]] DebayerParams *params)
{
	agc_.prepare(context.activeState.agc, frameContext.agc);

	/*
	 * The frame is lengthened to fit the exposure time. Keep it within
	 * this frame's maximum duration, whether the exposure time is manual,
	 * or automatic and computed for an earlier limit.
	 */
	const agc::Session &session = context.configuration.agc;
	const double maxLines = frameContext.agc.maxFrameDuration / session.lineDuration;
	frameContext.agc.exposure =
		std::min(frameContext.agc.exposure,
			 static_cast<uint32_t>(std::floor(maxLines + 1e-3)) - session.exposureMargin);
}

void Agc::process(IPAContext &context,
		  const uint32_t frame,
		  IPAFrameContext &frameContext,
		  const SwIspStats *stats,
		  ControlList &metadata)
{
	if (stats->valid) {
		/*
		 * Statistics come every few frames only. Move the exposure as
		 * far as a calculation on every frame would have, otherwise the
		 * exposure takes several times as long to settle as it should.
		 */
		const unsigned int frames =
			lastStatsFrame_ && frame > *lastStatsFrame_ ? frame - *lastStatsFrame_ : 1;
		lastStatsFrame_ = frame;

		/* \todo The histogram should come already adjusted. */
		auto histogram = stats->yHistogram;

		const unsigned int blackLevelHistIdx =
			context.activeState.blc.level * histogram.size() / 256;
		for (unsigned int i = 0; i < blackLevelHistIdx; i++)
			histogram[blackLevelHistIdx] += histogram[i];

		Histogram yHist({ histogram.begin() + blackLevelHistIdx, histogram.end() });

		agc_.process(context.configuration.agc, context.activeState.agc, frameContext.agc, {{
			.traits = AgcTraits(yHist),
			.yHist = yHist,
			.exposure = frameContext.sensor.exposure,
			.gain = frameContext.sensor.gain,
			.frames = frames,
		}}, metadata);
	} else {
		agc_.process(context.configuration.agc, context.activeState.agc, frameContext.agc, {}, metadata);
	}
}

REGISTER_IPA_ALGORITHM(Agc, "Agc")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
