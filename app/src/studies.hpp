#pragma once
#include "study.hpp"

#include <nlohmann/json.hpp>

// Each function calls the analysis (or sim) layer and returns what the tab draws. None of them throws:
// a failure comes back as a StudyResult with ok == false.
// Fixed demo rigs of the figure scripts (the layer functions take no rig): operatingPoint, chainSweep,
// capacity, loadTypes. On the loaded vehicle spec: motorMap, inverterMap, mission.
// On SPEC-1 against the virtual bench: benchCampaign.
namespace studies {
inline const char* const kOperatingPoint = "Operating Point";
inline const char* const kChainSweep = "Chain Sweep";
inline const char* const kMotorMap = "Motor Map";
inline const char* const kInverterMap = "Inverter Map";
inline const char* const kCapacity = "Capacity";
inline const char* const kLoadTypes = "Load Types";
inline const char* const kMission = "Mission";
inline const char* const kBenchCampaign = "Bench Campaign";
inline const char* const kShadowRun = "Shadow Run";

StudyResult operatingPoint();
StudyResult chainSweep();
StudyResult capacity();
StudyResult loadTypes();
StudyResult motorMap(const nlohmann::json& spec);
StudyResult inverterMap(const nlohmann::json& spec);
StudyResult mission(const nlohmann::json& spec);  // missionstudy.cpp, the only file that includes the sim layer
StudyResult benchCampaign();                      // campaign.cpp

// helpers shared by the study files
QVector<double> toQ(const std::vector<double>& v);
QVector<double> scaled(const std::vector<double>& v, double factor);
}  // namespace studies
