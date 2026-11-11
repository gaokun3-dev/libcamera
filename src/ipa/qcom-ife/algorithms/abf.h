/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Akisaira
 *
 * Qualcomm IFE adaptive Bayer filter
 */

#pragma once

#include <array>
#include <stdint.h>
#include <vector>

#include "algorithm.h"
#include "params.h"

namespace libcamera {

namespace ipa::qcom_ife::algorithms {

class Abf : public Algorithm
{
public:
	Abf() = default;
	~Abf() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPACameraSensorInfo &configInfo) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     QcomIfeParams *params) override;

private:
	using Nodes = std::array<uint16_t, IFE17X_ABF_NOISE_NODES>;

	struct Region {
		double gainStart;
		double gainEnd;
		std::array<double, IFE17X_ABF_NOISE_NODES> stddev;
	};

	Nodes noiseNodes(double gain) const;

	std::vector<Region> regions_;
	double edgeSoftness_;

	uint16_t blackLevel_;
	int16_t radialX_;
	int16_t radialY_;
	uint8_t r2Shift_;

	Nodes applied_;
	bool appliedValid_ = false;
};

} /* namespace ipa::qcom_ife::algorithms */

} /* namespace libcamera */
