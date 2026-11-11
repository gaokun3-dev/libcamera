/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Akisaira
 *
 * Qualcomm IFE (Titan 17x) AWB Bayer grid statistics
 */

#include "stats.h"

#include <algorithm>

/**
 * \file stats.h
 * \brief Configuration and parsing of the AWB Bayer grid statistics
 */

namespace libcamera {

namespace ipa::qcom_ife {

/**
 * \var kGridWidth
 * \brief Number of regions per row of the AWB Bayer grid
 */

/**
 * \var kGridHeight
 * \brief Number of region rows of the AWB Bayer grid
 */

/**
 * \var kPixelMax
 * \brief Full scale of the 14 bit pipeline the statistics are expressed in
 */

/**
 * \brief Write the AWB Bayer grid configuration to a parameters buffer
 * \param[in] params The parameters buffer
 *
 * The grid is the only source of statistics: the hardware produces none
 * without it. Both the Agc and the Awb algorithms call this function for the
 * first parameters buffer, so that the grid does not depend on either of them
 * being listed in the tuning file. The parameters buffer hands out the same
 * block to both.
 */
void fillGridConfig(QcomIfeParams *params)
{
	auto block = params->block<QcomIfeBlocks::AwbBg>();
	block.setEnabled(true);

	block->h_num = kGridWidth;
	block->v_num = kGridHeight;

	for (uint16_t &threshold : block->threshold)
		threshold = kGridThreshold;
}

/*
 * Compute the centre of each grid region in pixels of the IFE input, in the
 * order of the statistics buffer. The driver lays the regions out from the
 * frame size: with one IFE, kGridWidth columns of even width from the left
 * edge; with two, half of them over the left stripe and the other half over
 * the right one from \a dualSplit, each stripe's grid after the other.
 */
std::vector<Point> gridCentres(const Size &input, unsigned int dualSplit)
{
	const auto size = [](unsigned int length, unsigned int n, unsigned int lo,
			     unsigned int hi) {
		return std::clamp((length / n) & ~1U, lo, hi);
	};
	const unsigned int rh = size(input.height, kGridHeight, 2, 512);
	std::vector<Point> centres;

	centres.reserve(kGridWidth * kGridHeight);

	const auto add = [&](unsigned int x0, unsigned int width, unsigned int columns) {
		const unsigned int rw = size(width, columns, 6, 390);

		for (unsigned int r = 0; r < kGridHeight; r++)
			for (unsigned int c = 0; c < columns; c++)
				centres.emplace_back(static_cast<int>(x0 + c * rw + rw / 2),
						     static_cast<int>(r * rh + rh / 2));
	};

	if (dualSplit) {
		add(0, dualSplit, kGridWidth / 2);
		add(dualSplit, input.width - dualSplit, kGridWidth / 2);
	} else {
		add(0, input.width, kGridWidth);
	}

	return centres;
}

/**
 * \class GridStatistics
 * \brief Accessor for the AWB Bayer grid of a statistics buffer
 *
 * Each region of the grid holds, for each Bayer channel, the sum and the
 * number of the pixels at or below the channel threshold. The values are
 * taken after the black level subtraction and before the white balance gains.
 *
 * The regions of a grid have the same size, so each channel has the same
 * number of pixels in every region. The class finds that number as the
 * largest count of the channel over the grid: it is exact as soon as one
 * region holds no pixel above the threshold in that channel. A channel above
 * the threshold over the whole grid takes the largest count of the other
 * channels. With two IFEs each stripe has its own grid, the first half of the
 * records then the second, with regions of their own width: the counts are
 * found per stripe.
 */

/**
 * \enum GridStatistics::Channel
 * \brief Bayer channels of a grid region, in the order of the hardware
 * \var GridStatistics::Red
 * \brief Red pixels
 * \var GridStatistics::Blue
 * \brief Blue pixels
 * \var GridStatistics::GreenRed
 * \brief Green pixels on the red rows
 * \var GridStatistics::GreenBlue
 * \brief Green pixels on the blue rows
 * \var GridStatistics::NumChannels
 * \brief Number of channels
 */

/**
 * \brief Parse the AWB Bayer grid of a statistics buffer
 * \param[in] stats The statistics buffer
 */
GridStatistics::GridStatistics(const ife17x_stats_buffer *stats, bool dualIfe)
	: regions_(stats->awb_bg, kGridWidth * kGridHeight), dualIfe_(dualIfe), pixels_{}
{
	/*
	 * A full region's count, per stripe with two IFEs: the halves of the
	 * records are the two stripes' grids, whose regions differ in width (a
	 * 4208 pixel frame splits into 2112 and 2096 columns).
	 */
	unsigned int maxPixels = 0;

	for (const ife17x_awb_bg_region &region : regions_) {
		auto &pixels = pixels_[half(region)];

		for (unsigned int c = 0; c < NumChannels; c++) {
			pixels[c] = std::max<unsigned int>(pixels[c], region.count[c]);
			maxPixels = std::max<unsigned int>(maxPixels, region.count[c]);
		}
	}

	for (auto &half : pixels_) {
		const unsigned int halfMax = *std::max_element(half.begin(), half.end());

		for (unsigned int &pixels : half) {
			if (!pixels)
				pixels = halfMax ? halfMax : maxPixels;
		}
	}

	empty_ = !maxPixels;
}

/**
 * \fn GridStatistics::regions()
 * \brief Retrieve the regions of the grid, in row order
 * \return The regions of the grid
 */

/**
 * \fn GridStatistics::pixels()
 * \brief Retrieve the number of pixels of a channel in a full region
 * \param[in] region A region of the grid
 * \param[in] channel The channel
 * \return The number of pixels of \a channel in \a region when none is above
 * the thresholds, or 0 if the grid is empty
 */

/**
 * \fn GridStatistics::empty()
 * \brief Tell whether the grid counted no pixel at all
 *
 * The grid write master has nothing to write before the grid runs, so an
 * empty grid is taken for a frame with every pixel above the thresholds.
 *
 * \return True if no region counted any pixel
 */

} /* namespace ipa::qcom_ife */

} /* namespace libcamera */
