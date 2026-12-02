#pragma once
#include "propertyinspector.hpp"

#include <QString>
#include <QVector>
#include <nlohmann/json.hpp>

// Labels, units and limits of the numeric keys of a vehicle spec (motor, inverter, cell, pack,
// propeller, propeller_table, airframe). A numeric key that is not in the table is shown under
// its raw name without a unit.
//
// Inspector keys of spec parameters are "spec|<block>|<key>".
namespace paramtable {

// The editable parameters of one spec block, in spec order. `group` is the inspector group title.
QVector<Param> specParams(const nlohmann::json& spec, const QString& block, const QString& group);

// "spec|motor|k_e" into block and key. False if the text is not a spec key.
bool splitSpecKey(const QString& inspectorKey, QString& block, QString& key);

// Writes the value into the spec. Keys that are whole numbers in the table (pole_pairs, n_series)
// are stored as integers. Throws std::out_of_range if the block or key does not exist.
void applyToSpec(nlohmann::json& spec, const QString& block, const QString& key, double value);

// The table row of block.key (value 0). False if there is none (used by the self-test).
bool lookup(const QString& block, const QString& key, Param& out);

}  // namespace paramtable
