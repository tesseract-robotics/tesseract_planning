#ifndef TESSERACT_TIME_PARAMETERIZATION_TOPPRA_CEREAL_SERIALIZATION_IMPL_HPP
#define TESSERACT_TIME_PARAMETERIZATION_TOPPRA_CEREAL_SERIALIZATION_IMPL_HPP

// These must be include before calling macro CEREAL_REGISTER_TYPE
#include <cereal/archives/binary.hpp>
#include <cereal/archives/xml.hpp>
#include <cereal/archives/json.hpp>

CEREAL_REGISTER_TYPE(tesseract::time_parameterization::ToppraCompositeProfile)
CEREAL_REGISTER_TYPE(tesseract::time_parameterization::ToppraMoveProfile)

CEREAL_REGISTER_POLYMORPHIC_RELATION(tesseract::common::Profile,
                                     tesseract::time_parameterization::ToppraCompositeProfile)

CEREAL_REGISTER_POLYMORPHIC_RELATION(tesseract::common::Profile, tesseract::time_parameterization::ToppraMoveProfile)

#endif  // TESSERACT_TIME_PARAMETERIZATION_TOPPRA_CEREAL_SERIALIZATION_IMPL_HPP
