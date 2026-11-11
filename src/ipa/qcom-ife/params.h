/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2025, Ideas On Board
 * Copyright (C) 2026, Akisaira
 *
 * Qualcomm IFE (Titan 17x) ISP Parameters
 */

#pragma once

#include <stdint.h>

#include <linux/media/qcom/ife17x-config.h>
#include <linux/videodev2.h>

#include <libipa/v4l2_params.h>

namespace libcamera {

namespace ipa::qcom_ife {

enum class QcomIfeBlocks : uint16_t {
	Bls,
	Wb,
	Ccm,
	Gamma,
	AwbBg,
	Pdpc,
	Bf,
	Abf,
	Bpc,
	Lsc,
	Bhist,
};

namespace details {

template<QcomIfeBlocks B>
struct block_type {
};

#define QCOM_IFE_DEFINE_BLOCK_TYPE(id, cfgType, blkType)			\
template<>								\
struct block_type<QcomIfeBlocks::id> {					\
	using type = struct ife17x_params_##cfgType;			\
	static constexpr ife17x_params_block_type blockType =		\
		ife17x_params_block_type::IFE17X_PARAMS_BLOCK_##blkType;\
}

QCOM_IFE_DEFINE_BLOCK_TYPE(Bls,		bls,		BLS);
QCOM_IFE_DEFINE_BLOCK_TYPE(Wb,		wb,		WB);
QCOM_IFE_DEFINE_BLOCK_TYPE(Ccm,		ccm,		CCM);
QCOM_IFE_DEFINE_BLOCK_TYPE(Gamma,	gamma,		GAMMA);
QCOM_IFE_DEFINE_BLOCK_TYPE(AwbBg,	awb_bg,		AWB_BG);
QCOM_IFE_DEFINE_BLOCK_TYPE(Pdpc,	pdpc,		PDPC);
QCOM_IFE_DEFINE_BLOCK_TYPE(Bf,		bf,		BF);
QCOM_IFE_DEFINE_BLOCK_TYPE(Abf,		abf,		ABF);
QCOM_IFE_DEFINE_BLOCK_TYPE(Bpc,		bpc,		BPC);
QCOM_IFE_DEFINE_BLOCK_TYPE(Lsc,		lsc,		LSC);
QCOM_IFE_DEFINE_BLOCK_TYPE(Bhist,	bhist,		BHIST);

struct param_traits {
	using id_type = QcomIfeBlocks;

	template<id_type Id>
	using id_to_details = block_type<Id>;
};

} /* namespace details */

class QcomIfeParams : public V4L2Params<details::param_traits>
{
public:
	QcomIfeParams(std::span<uint8_t> data)
		: V4L2Params(data, V4L2_ISP_PARAMS_VERSION_V1)
	{
	}
};

} /* namespace ipa::qcom_ife */

} /* namespace libcamera */
