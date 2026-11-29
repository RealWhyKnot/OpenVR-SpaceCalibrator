#pragma once

#include <cmath>
#include <limits>

namespace spacecal::autodetect {

	struct Confidence
	{
		int best = -1;
		double first = std::numeric_limits<double>::infinity();
		double second = std::numeric_limits<double>::infinity();

		void Add(int id, double score)
		{
			if (score < first) {
				second = first;
				first = score;
				best = id;
			}
			else if (score < second) {
				second = score;
			}
		}

		int Winner() const { return first <= 1.0 && second - first >= 0.35 ? best : -1; }
	};

}
