/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Ideas On Board
 * Copyright (C) 2026, Akisaira
 *
 * Qualcomm IFE Color Correction Matrix control algorithm
 */

#pragma once

#include <libcamera/controls.h>

#include "libcamera/internal/value_node.h"

#include "libipa/ccm.h"
#include "libipa/fixedpoint.h"

#include "algorithm.h"
#include "ipa_context.h"
#include "params.h"

namespace libcamera {

namespace ipa::qcom_ife::algorithms {

class Ccm : public Algorithm
{
public:
	Ccm() {}
	~Ccm() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPACameraSensorInfo &configInfo) override;
	void queueRequest(IPAContext &context,
			  const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     QcomIfeParams *params) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const ife17x_stats_buffer *stats,
		     ControlList &metadata) override;

private:
	void setParameters(QcomIfeParams *params, const IPAFrameContext &frameContext);

	/*
	 * The coefficients are signed 12 bit values, 1.0 = 128 with no extra
	 * fractional bits, i.e. Q<5, 7> including the sign bit.
	 */
	CcmAlgorithm<Q<5, 7>> ccmAlgo_;
};

} /* namespace ipa::qcom_ife::algorithms */

} /* namespace libcamera */
