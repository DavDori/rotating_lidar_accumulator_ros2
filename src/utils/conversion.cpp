#include "scan_accumulator/utils/conversion.hpp"

namespace sa::utils {
std::vector<float> convToFloat(const std::vector<double>& input) {
    return std::vector<float>(input.begin(), input.end());
}
}  // namespace sa::utils