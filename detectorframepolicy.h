#pragma once

enum class DetectorAcquisitionPurpose
{
    SingleFrame,
    ContinuousSave,
    PreviewOnly
};

constexpr bool shouldEmitContinuousFrame(DetectorAcquisitionPurpose purpose)
{
    return purpose == DetectorAcquisitionPurpose::ContinuousSave;
}
