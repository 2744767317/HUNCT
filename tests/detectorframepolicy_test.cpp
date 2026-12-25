#include "detectorframepolicy.h"

#include <iostream>

int main()
{
    if (shouldEmitContinuousFrame(DetectorAcquisitionPurpose::SingleFrame)) {
        std::cerr << "single-frame route is incorrect\n";
        return 1;
    }

    if (!shouldEmitContinuousFrame(DetectorAcquisitionPurpose::ContinuousSave)) {
        std::cerr << "continuous-save route is incorrect\n";
        return 2;
    }

    if (shouldEmitContinuousFrame(DetectorAcquisitionPurpose::PreviewOnly)) {
        std::cerr << "preview-only route is incorrect\n";
        return 3;
    }

    std::cout << "detector frame policy tests passed\n";
    return 0;
}
