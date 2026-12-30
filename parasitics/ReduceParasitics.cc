// OpenSTA, Static Timing Analyzer
// Copyright (c) 2026, Parallax Software, Inc.
// 
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
// 
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.
// 
// You should have received a copy of the GNU General Public License
// along with this program. If not, see <https://www.gnu.org/licenses/>.
// 
// The origin of this software must not be misrepresented; you must not
// claim that you wrote the original software.
// 
// Altered source versions must be plainly marked as such, and must not be
// misrepresented as being the original software.
// 
// This notice may not be removed or altered from any source distribution.

#include "ReduceParasitics.hh"

#include <algorithm>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "Debug.hh"
#include "Error.hh"
#include "Liberty.hh"
#include "MinMax.hh"
#include "Network.hh"
#include "Parasitics.hh"
#include "Scene.hh"
#include "Sdc.hh"

namespace sta {

using ParasiticNodeValueMap = std::unordered_map<ParasiticNode *, double>;
using ResistorCurrentMap = std::unordered_map<ParasiticResistor *, double>;
using ParasiticResistorSet = std::unordered_set<ParasiticResistor *>;
using ParasiticNodeSet = std::unordered_set<ParasiticNode *>;

class ReduceToPi : public StaState
{
public:
  ReduceToPi(StaState *sta);
  void initTopology(const Parasitic *parasitic_network,
                    Parasitics *parasitics);
  void reduceToPi(const Parasitic *parasitic_network,
                  const Pin *drvr_pin,
                  ParasiticNode *drvr_node,
                  float coupling_cap_factor,
                  const RiseFall *rf,
                  const Scene *scene,
                  const MinMax *min_max,
                  float &c2,
                  float &rpi,
                  float &c1,
                  bool topology_ready = false);
  bool pinCapsOneValue() { return pin_caps_one_value_; }

protected:
  void reducePiDfs(const Pin *drvr_pin,
                   ParasiticNode *node,
                   ParasiticResistor *from_res,
                   double src_resistance,
                   double &y1,
                   double &y2,
                   double &y3,
                   double &dwn_cap,
                   double &max_resistance);
  void visit(ParasiticNode *node);
  bool isVisited(ParasiticNode *node);
  void leave(ParasiticNode *node);
  void setDownstreamCap(ParasiticNode *node,
                        float cap);
  float downstreamCap(ParasiticNode *node);
  float pinCapacitance(ParasiticNode *node);
  bool isLoopResistor(ParasiticResistor *resistor);
  void markLoopResistor(ParasiticResistor *resistor);

  Parasitics *parasitics_;
  bool includes_pin_caps_;
  float coupling_cap_multiplier_ {1.0};
  const RiseFall *rf_ {nullptr};
  const Scene *scene_ {nullptr};
  const MinMax *min_max_ {nullptr};
  ParasiticNodeResistorMap resistor_map_;
  ParasiticNodeCapacitorMap capacitor_map_;

  ParasiticNodeSet visited_nodes_;
  ParasiticNodeValueMap node_values_;
  ParasiticResistorSet loop_resistors_;
  bool pin_caps_one_value_ {true};
};

ReduceToPi::ReduceToPi(StaState *sta) :
  StaState(sta)
{
}

void
ReduceToPi::initTopology(const Parasitic *parasitic_network,
                         Parasitics *parasitics)
{
  resistor_map_ = parasitics->parasiticNodeResistorMap(parasitic_network);
  capacitor_map_ = parasitics->parasiticNodeCapacitorMap(parasitic_network);
  const size_t est_nodes = resistor_map_.size() + 2;
  visited_nodes_.reserve(est_nodes);
  node_values_.reserve(est_nodes);
}

// "Modeling the Driving-Point Characteristic of Resistive
// Interconnect for Accurate Delay Estimation", Peter O'Brien and
// Thomas Savarino, Proceedings of the 1989 Design Automation
// Conference.
void
ReduceToPi::reduceToPi(const Parasitic *parasitic_network,
                       const Pin *drvr_pin,
                       ParasiticNode *drvr_node,
                       float coupling_cap_factor,
                       const RiseFall *rf,
                       const Scene *scene,
                       const MinMax *min_max,
                       float &c2,
                       float &rpi,
                       float &c1,
                       bool topology_ready)
{
  coupling_cap_multiplier_ = coupling_cap_factor;
  rf_ = rf;
  scene_ = scene;
  min_max_ = min_max;
  parasitics_ = scene_->parasitics(min_max);
  includes_pin_caps_ = parasitics_->includesPinCaps(parasitic_network);
  if (!topology_ready) {
    initTopology(parasitic_network, parasitics_);
  }
  else {
    visited_nodes_.clear();
    node_values_.clear();
    loop_resistors_.clear();
    pin_caps_one_value_ = true;
  }

  double y1, y2, y3, dcap;
  double max_resistance = 0.0;
  reducePiDfs(drvr_pin, drvr_node, nullptr, 0.0,
              y1, y2, y3, dcap, max_resistance);

  if (y2 == 0.0 && y3 == 0.0) {
    // Capacitive load.
    c1 = y1;
    c2 = 0.0;
    rpi = 0.0;
  }
  else {
    c1 = y2 * y2 / y3;
    c2 = y1 - y2 * y2 / y3;
    rpi = -y3 * y3 / (y2 * y2 * y2);
  }
  debugPrint(debug_, "parasitic_reduce", 2,
             " Pi model c2={:.3g} rpi={:.3g} c1={:.3g} max_r={:.3g}",
             c2, rpi, c1, max_resistance);
}

// Find admittance moments using an explicit heap stack to avoid recursion
// stack overflow on deep RC chains.
void
ReduceToPi::reducePiDfs(const Pin *drvr_pin,
                        ParasiticNode *node,
                        ParasiticResistor *from_res,
                        double src_resistance,
                        double &y1,
                        double &y2,
                        double &y3,
                        double &dwn_cap,
                        double &max_resistance)
{
  (void)drvr_pin;
  using ResistorSeq = ParasiticNodeResistorMap::mapped_type;
  struct PiFrame
  {
    ParasiticNode *node;
    ParasiticResistor *from_res;
    double parent_r;
    double src_resistance;
    const ResistorSeq *resistors;
    size_t next_idx;
    double y1;
    double y2;
    double y3;
    double dwn_cap;
  };

  auto makeFrame = [&](ParasiticNode *n,
                       ParasiticResistor *fres,
                       double parent_r,
                       double src_r) -> PiFrame {
    double coupling_cap = 0.0;
    if (!capacitor_map_.empty()) {
      auto cap_it = capacitor_map_.find(n);
      if (cap_it != capacitor_map_.end()) {
        for (ParasiticCapacitor *capacitor : cap_it->second)
          coupling_cap += parasitics_->value(capacitor);
      }
    }

    double dc = parasitics_->nodeGndCap(n)
      + coupling_cap * coupling_cap_multiplier_
      + pinCapacitance(n);
    max_resistance = std::max(max_resistance, src_r);
    visit(n);
    auto res_it = resistor_map_.find(n);
    const ResistorSeq *res_seq =
      (res_it != resistor_map_.end()) ? &res_it->second : nullptr;
    return PiFrame{n, fres, parent_r, src_r, res_seq, 0, dc, 0.0, 0.0, dc};
  };

  std::vector<PiFrame> stack;
  stack.reserve(std::min<size_t>(resistor_map_.size() + 1, 64));
  stack.push_back(makeFrame(node, from_res, 0.0, src_resistance));

  while (!stack.empty()) {
    PiFrame &frame = stack.back();
    bool pushed = false;
    if (frame.resistors != nullptr) {
      const size_t nres = frame.resistors->size();
      while (frame.next_idx < nres) {
        ParasiticResistor *resistor = (*frame.resistors)[frame.next_idx++];
        if (!isLoopResistor(resistor)) {
          ParasiticNode *onode = parasitics_->otherNode(resistor, frame.node);
          // Skip self-loop resistors with identical from/to nodes.
          if (onode != frame.node && resistor != frame.from_res) {
            if (isVisited(onode)) {
              // Resistor loop.
              debugPrint(debug_, "parasitic_reduce", 2,
                         " loop detected thru resistor {}",
                         parasitics_->id(resistor));
              markLoopResistor(resistor);
            }
            else {
              double r = parasitics_->value(resistor);
              double child_src_r = frame.src_resistance + r;
              stack.push_back(makeFrame(onode, resistor, r, child_src_r));
              pushed = true;
              break;
            }
          }
        }
      }
    }
    if (pushed)
      continue;

    PiFrame finished = stack.back();
    stack.pop_back();
    setDownstreamCap(finished.node, finished.dwn_cap);
    leave(finished.node);
    debugPrint(debug_, "parasitic_reduce", 3,
               " node {} y1={:.3g} y2={:.3g} y3={:.3g} cap={:.3g}",
               parasitics_->name(finished.node),
               finished.y1,
               finished.y2,
               finished.y3,
               finished.dwn_cap);

    if (stack.empty()) {
      y1 = finished.y1;
      y2 = finished.y2;
      y3 = finished.y3;
      dwn_cap = finished.dwn_cap;
    }
    else {
      PiFrame &parent = stack.back();
      const double r = finished.parent_r;
      const double yd1 = finished.y1;
      const double yd2 = finished.y2;
      const double yd3 = finished.y3;
      const double dcap = finished.dwn_cap;
      // Rule 3.  Upstream traversal of a series resistor.
      // Rule 4.  Parallel admittances add.
      parent.y1 += yd1;
      parent.y2 += yd2 - r * yd1 * yd1;
      parent.y3 += yd3 - 2 * r * yd1 * yd2 + r * r * yd1 * yd1 * yd1;
      parent.dwn_cap += dcap;
    }
  }
}

float
ReduceToPi::pinCapacitance(ParasiticNode *node)
{
  const Pin *pin = parasitics_->pin(node);
  float pin_cap = 0.0;
  if (pin) {
    Port *port = network_->port(pin);
    LibertyPort *lib_port = network_->libertyPort(port);
    const Sdc *sdc = scene_->sdc();
    if (lib_port) {
      if (!includes_pin_caps_) {
        pin_cap = sdc->pinCapacitance(pin, rf_, scene_, min_max_);
        pin_caps_one_value_ &= lib_port->capacitanceIsOneValue();
      }
    }
    else if (network_->isTopLevelPort(pin))
      pin_cap = sdc->portExtCap(port, rf_, min_max_);
  }
  return pin_cap;
}

void
ReduceToPi::visit(ParasiticNode *node)
{
  visited_nodes_.insert(node);
}

bool
ReduceToPi::isVisited(ParasiticNode *node)
{
  return visited_nodes_.contains(node);
}

void
ReduceToPi::leave(ParasiticNode *node)
{
  visited_nodes_.erase(node);
}

bool
ReduceToPi::isLoopResistor(ParasiticResistor *resistor)
{
  return !loop_resistors_.empty() && loop_resistors_.contains(resistor);
}

void
ReduceToPi::markLoopResistor(ParasiticResistor *resistor)
{
  loop_resistors_.insert(resistor);
}

void
ReduceToPi::setDownstreamCap(ParasiticNode *node,
                             float cap)
{
  node_values_[node] = cap;
}

float
ReduceToPi::downstreamCap(ParasiticNode *node)
{
  return node_values_[node];
}

////////////////////////////////////////////////////////////////

class ReduceToPiElmore : public ReduceToPi
{
public:
  ReduceToPiElmore(StaState *sta);
  Parasitic *makePiElmore(const Parasitic *parasitic_network,
                          const Pin *drvr_pin,
                          ParasiticNode *drvr_node,
                          float coupling_cap_factor,
                          const RiseFall *rf,
                          const Scene *scene,
                          const MinMax *min_max,
                          bool topology_ready = false);
  void reduceElmoreDfs(const Pin *drvr_pin,
                       ParasiticNode *node,
                       ParasiticResistor *from_res,
                       double elmore,
                       Parasitic *pi_elmore);
};

Parasitic *
reduceToPiElmore(const Parasitic *parasitic_network,
                 const Pin *drvr_pin,
                 const RiseFall *rf,
                 float coupling_cap_factor,
                 const Scene *scene,
                 const MinMax *min_max,
                 StaState *sta)
{
  Parasitics *parasitics = scene->parasitics(min_max);
  ParasiticNode *drvr_node =
    parasitics->findParasiticNode(parasitic_network, drvr_pin);
  if (drvr_node) {
    debugPrint(sta->debug(), "parasitic_reduce", 1, "Reduce driver {} {} {}",
               sta->network()->pathName(drvr_pin),
               rf->shortName(),
               min_max->to_string());
    ReduceToPiElmore reducer(sta);
    return reducer.makePiElmore(parasitic_network, drvr_pin, drvr_node,
                                coupling_cap_factor, rf, scene, min_max);
  }
  return nullptr;
}

void
reduceToPiElmoreBatch(const Parasitic *parasitic_network,
                      const Pin *drvr_pin,
                      float coupling_cap_factor,
                      const Scene *scene,
                      const MinMax *min_max,
                      StaState *sta)
{
  Parasitics *parasitics = scene->parasitics(min_max);
  ParasiticNode *drvr_node =
    parasitics->findParasiticNode(parasitic_network, drvr_pin);
  if (drvr_node) {
    ReduceToPiElmore reducer(sta);
    reducer.initTopology(parasitic_network, parasitics);
    for (const RiseFall *rf : RiseFall::range()) {
      debugPrint(sta->debug(), "parasitic_reduce", 1, "Reduce driver {} {} {}",
                 sta->network()->pathName(drvr_pin),
                 rf->shortName(),
                 min_max->to_string());
      reducer.makePiElmore(parasitic_network, drvr_pin, drvr_node,
                           coupling_cap_factor, rf, scene, min_max, true);
    }
  }
}

void
reduceToPiElmoreBatch(const Parasitic *parasitic_network,
                      const Pin *drvr_pin,
                      float coupling_cap_factor,
                      const Scene *scene,
                      const MinMaxAll *min_max,
                      StaState *sta)
{
  Parasitics *first_parasitics = nullptr;
  for (const MinMax *mm : min_max->range()) {
    first_parasitics = scene->parasitics(mm);
    if (first_parasitics)
      break;
  }
  if (!first_parasitics)
    return;
  ParasiticNode *drvr_node =
    first_parasitics->findParasiticNode(parasitic_network, drvr_pin);
  if (!drvr_node)
    return;
  ReduceToPiElmore reducer(sta);
  reducer.initTopology(parasitic_network, first_parasitics);
  for (const RiseFall *rf : RiseFall::range()) {
    for (const MinMax *mm : min_max->range()) {
      debugPrint(sta->debug(), "parasitic_reduce", 1, "Reduce driver {} {} {}",
                 sta->network()->pathName(drvr_pin),
                 rf->shortName(),
                 mm->to_string());
      reducer.makePiElmore(parasitic_network, drvr_pin, drvr_node,
                           coupling_cap_factor, rf, scene, mm, true);
    }
  }
}

ReduceToPiElmore::ReduceToPiElmore(StaState *sta) :
  ReduceToPi(sta)
{
}

Parasitic *
ReduceToPiElmore::makePiElmore(const Parasitic *parasitic_network,
                               const Pin *drvr_pin,
                               ParasiticNode *drvr_node,
                               float coupling_cap_factor,
                               const RiseFall *rf,
                               const Scene *scene,
                               const MinMax *min_max,
                               bool topology_ready)
{
  float c2, rpi, c1;
  reduceToPi(parasitic_network, drvr_pin, drvr_node, coupling_cap_factor,
             rf, scene, min_max, c2, rpi, c1, topology_ready);
  Parasitic *pi_elmore = parasitics_->makePiElmore(drvr_pin, rf, min_max,
                                                   c2, rpi, c1);
  parasitics_->setIsReducedParasiticNetwork(pi_elmore, true);
  reduceElmoreDfs(drvr_pin, drvr_node, nullptr, 0.0, pi_elmore);
  return pi_elmore;
}

// Find elmore delays on 2nd DFS search using downstream capacitances
// set by reducePiDfs (explicit heap stack).
void
ReduceToPiElmore::reduceElmoreDfs(const Pin *drvr_pin,
                                  ParasiticNode *node,
                                  ParasiticResistor *from_res,
                                  double elmore,
                                  Parasitic *pi_elmore)
{
  (void)drvr_pin;
  using ResistorSeq = ParasiticNodeResistorMap::mapped_type;
  struct ElmoreFrame
  {
    ParasiticNode *node;
    ParasiticResistor *from_res;
    double elmore;
    const ResistorSeq *resistors;
    size_t next_idx;
  };

  auto makeFrame = [&](ParasiticNode *n,
                       ParasiticResistor *fres,
                       double el) -> ElmoreFrame {
    const Pin *pin = parasitics_->pin(n);
    if (fres && pin) {
      if (network_->isLoad(pin)) {
        debugPrint(debug_, "parasitic_reduce", 2, " Load {} elmore={:.3g}",
                   network_->pathName(pin),
                   el);
        parasitics_->setElmore(pi_elmore, pin, el);
      }
    }
    visit(n);
    auto res_it = resistor_map_.find(n);
    const ResistorSeq *res_seq =
      (res_it != resistor_map_.end()) ? &res_it->second : nullptr;
    return ElmoreFrame{n, fres, el, res_seq, 0};
  };

  std::vector<ElmoreFrame> stack;
  stack.reserve(std::min<size_t>(resistor_map_.size() + 1, 64));
  stack.push_back(makeFrame(node, from_res, elmore));

  while (!stack.empty()) {
    ElmoreFrame &frame = stack.back();
    bool pushed = false;
    if (frame.resistors != nullptr) {
      const size_t nres = frame.resistors->size();
      while (frame.next_idx < nres) {
        ParasiticResistor *resistor = (*frame.resistors)[frame.next_idx++];
        ParasiticNode *onode = parasitics_->otherNode(resistor, frame.node);
        if (resistor != frame.from_res
            && !isVisited(onode)
            && !isLoopResistor(resistor)) {
          float r = parasitics_->value(resistor);
          double onode_elmore = frame.elmore + r * downstreamCap(onode);
          stack.push_back(makeFrame(onode, resistor, onode_elmore));
          pushed = true;
          break;
        }
      }
    }
    if (!pushed) {
      leave(frame.node);
      stack.pop_back();
    }
  }
}

////////////////////////////////////////////////////////////////

class ReduceToPiPoleResidue2 : public ReduceToPi
{
public:
  ReduceToPiPoleResidue2(StaState *sta);
  ~ReduceToPiPoleResidue2() override;
  void findPolesResidues(const Parasitic *parasitic_network,
                         Parasitic *pi_pole_residue,
                         const Pin *drvr_pin,
                         ParasiticNode *drvr_node);
  Parasitic *makePiPoleResidue2(const Parasitic *parasitic_network,
                                const Pin *drvr_pin,
                                ParasiticNode *drvr_node,
                                float coupling_cap_factor,
                                const RiseFall *rf,
                                const Scene *scene,
                                const MinMax *min_max);

private:
  void findMoments(const Pin *drvr_pin,
                   ParasiticNode *drvr_node,
                   int moment_count);
  void findMoments(const Pin *drvr_pin,
                   ParasiticNode *node,
                   double from_volt,
                   ParasiticResistor *from_res,
                   int moment_index);
  double findBranchCurrents(const Pin *drvr_pin,
                            ParasiticNode *node,
                            ParasiticResistor *from_res,
                            int moment_index);
  double moment(ParasiticNode *node,
                int moment_index);
  void setMoment(ParasiticNode *node,
                 double moment,
                 int moment_index);
  double current(ParasiticResistor *res);
  void setCurrent(ParasiticResistor *res,
                  double i);
  void findPolesResidues(Parasitic *pi_pole_residue,
                         const Pin *drvr_pin,
                         const Pin *load_pin,
                         ParasiticNode *load_node);

  // Resistor/capacitor currents.
  ResistorCurrentMap currents_;
  ParasiticNodeValueMap *moments_ {nullptr};
};

ReduceToPiPoleResidue2::ReduceToPiPoleResidue2(StaState *sta) :
  ReduceToPi(sta)
{
}

// The interconnect moments are found using RICE.
// "RICE: Rapid Interconnect Circuit Evaluation Using AWE",
// Curtis Ratzlaff and Lawrence Pillage, IEEE Transactions on
// Computer-Aided Design of Integrated Circuits and Systems,
// Vol 13, No 6, June 1994, pg 763-776.
//
// The poles and residues are found using these algorithms.
// "An Explicit RC-Circuit Delay Approximation Based on the First
// Three Moments of the Impulse Response", Proceedings of the 33rd
// Design Automation Conference, 1996, pg 611-616.
Parasitic *
reduceToPiPoleResidue2(const Parasitic *parasitic_network,
                       const Pin *drvr_pin,
                       const RiseFall *rf,
                       float coupling_cap_factor,
                       const Scene *scene,
                       const MinMax *min_max,
                       StaState *sta)
{
  Parasitics *parasitics = scene->parasitics(min_max);
  ParasiticNode *drvr_node =
    parasitics->findParasiticNode(parasitic_network, drvr_pin);
  if (drvr_node) {
    debugPrint(sta->debug(), "parasitic_reduce", 1, "Reduce driver {}",
               sta->network()->pathName(drvr_pin));
    ReduceToPiPoleResidue2 reducer(sta);
    return reducer.makePiPoleResidue2(parasitic_network, drvr_pin, drvr_node,
                                      coupling_cap_factor, rf,
                                      scene, min_max);
  }
  return nullptr;
}

Parasitic *
ReduceToPiPoleResidue2::makePiPoleResidue2(const Parasitic *parasitic_network,
                                           const Pin *drvr_pin,
                                           ParasiticNode *drvr_node,
                                           float coupling_cap_factor,
                                           const RiseFall *rf,
                                           const Scene *scene,
                                           const MinMax *min_max)
{
  float c2, rpi, c1;
  reduceToPi(parasitic_network, drvr_pin, drvr_node,
             coupling_cap_factor, rf, scene, min_max,
             c2, rpi, c1);
  Parasitic *pi_pole_residue = parasitics_->makePiPoleResidue(drvr_pin,
                                                              rf, min_max,
                                                              c2, rpi, c1);
  parasitics_->setIsReducedParasiticNetwork(pi_pole_residue, true);
  findPolesResidues(parasitic_network, pi_pole_residue, drvr_pin, drvr_node);
  return pi_pole_residue;
}

ReduceToPiPoleResidue2::~ReduceToPiPoleResidue2()
{
  delete [] moments_;
}

void
ReduceToPiPoleResidue2::findPolesResidues(const Parasitic *parasitic_network,
                                          Parasitic *pi_pole_residue,
                                          const Pin *drvr_pin,
                                          ParasiticNode *drvr_node)
{
  moments_ = new ParasiticNodeValueMap[4];
  findMoments(drvr_pin, drvr_node, 4);

  PinConnectedPinIterator *pin_iter = network_->connectedPinIterator(drvr_pin);
  while (pin_iter->hasNext()) {
    const Pin *pin = pin_iter->next();
    if (network_->isLoad(pin)) {
      ParasiticNode *load_node =
        parasitics_->findParasiticNode(parasitic_network, pin);
      if (load_node) {
        findPolesResidues(pi_pole_residue, drvr_pin, pin, load_node);
      }
    }
  }
  delete pin_iter;
}

void
ReduceToPiPoleResidue2::findMoments(const Pin *drvr_pin,
                                    ParasiticNode *drvr_node,
                                    int moment_count)
{
  // Driver model thevenin resistance.
  double rd = 0.0;
  // Zero'th moments are all 1 because Vin(0)=1 and there is no
  // current thru the resistors.  Thus, there is no point in doing a
  // pass to find the zero'th moments.
  for (int moment_index = 1; moment_index < moment_count; moment_index++) {
    double rd_i = findBranchCurrents(drvr_pin, drvr_node, nullptr, moment_index);
    double rd_volt = rd_i * rd;
    setMoment(drvr_node, 0.0, moment_index);
    findMoments(drvr_pin, drvr_node, -rd_volt, nullptr, moment_index);
  }
}

double
ReduceToPiPoleResidue2::findBranchCurrents(const Pin *drvr_pin,
                                           ParasiticNode *node,
                                           ParasiticResistor *from_res,
                                           int moment_index)
{
  (void)drvr_pin;
  using ResistorSeq = ParasiticNodeResistorMap::mapped_type;
  struct CurrentFrame
  {
    ParasiticNode *node;
    ParasiticResistor *from_res;
    const ResistorSeq *resistors;
    size_t next_idx;
    double branch_i;
  };

  auto makeFrame = [&](ParasiticNode *n,
                       ParasiticResistor *fres) -> CurrentFrame {
    visit(n);
    auto res_it = resistor_map_.find(n);
    const ResistorSeq *res_seq =
      (res_it != resistor_map_.end()) ? &res_it->second : nullptr;
    return CurrentFrame{n, fres, res_seq, 0, 0.0};
  };

  std::vector<CurrentFrame> stack;
  stack.reserve(std::min<size_t>(resistor_map_.size() + 1, 64));
  stack.push_back(makeFrame(node, from_res));

  double result = 0.0;
  while (!stack.empty()) {
    CurrentFrame &frame = stack.back();
    bool pushed = false;
    if (frame.resistors != nullptr) {
      const size_t nres = frame.resistors->size();
      while (frame.next_idx < nres) {
        ParasiticResistor *resistor = (*frame.resistors)[frame.next_idx++];
        ParasiticNode *onode = parasitics_->otherNode(resistor, frame.node);
        // Skip self-loop resistors with identical from/to nodes.
        if (onode != frame.node
            && resistor != frame.from_res
            && !isVisited(onode)
            && !isLoopResistor(resistor)) {
          stack.push_back(makeFrame(onode, resistor));
          pushed = true;
          break;
        }
      }
    }
    if (pushed)
      continue;

    CurrentFrame finished = stack.back();
    stack.pop_back();
    double coupling_cap = 0.0;
    if (!capacitor_map_.empty()) {
      auto cap_it = capacitor_map_.find(finished.node);
      if (cap_it != capacitor_map_.end()) {
        for (ParasiticCapacitor *capacitor : cap_it->second)
          coupling_cap += parasitics_->value(capacitor);
      }
    }

    double cap = parasitics_->nodeGndCap(finished.node)
      + coupling_cap * coupling_cap_multiplier_
      + pinCapacitance(finished.node);
    finished.branch_i += cap * moment(finished.node, moment_index - 1);
    leave(finished.node);
    if (finished.from_res) {
      setCurrent(finished.from_res, finished.branch_i);
      debugPrint(debug_, "parasitic_reduce", 3, " res i={:.3g}", finished.branch_i);
    }

    if (stack.empty())
      result = finished.branch_i;
    else
      stack.back().branch_i += finished.branch_i;
  }
  return result;
}

void
ReduceToPiPoleResidue2::findMoments(const Pin *drvr_pin,
                                    ParasiticNode *node,
                                    double from_volt,
                                    ParasiticResistor *from_res,
                                    int moment_index)
{
  (void)drvr_pin;
  using ResistorSeq = ParasiticNodeResistorMap::mapped_type;
  struct MomentFrame
  {
    ParasiticNode *node;
    double from_volt;
    ParasiticResistor *from_res;
    const ResistorSeq *resistors;
    size_t next_idx;
  };

  auto makeFrame = [&](ParasiticNode *n,
                       double volt,
                       ParasiticResistor *fres) -> MomentFrame {
    visit(n);
    auto res_it = resistor_map_.find(n);
    const ResistorSeq *res_seq =
      (res_it != resistor_map_.end()) ? &res_it->second : nullptr;
    return MomentFrame{n, volt, fres, res_seq, 0};
  };

  std::vector<MomentFrame> stack;
  stack.reserve(std::min<size_t>(resistor_map_.size() + 1, 64));
  stack.push_back(makeFrame(node, from_volt, from_res));

  while (!stack.empty()) {
    MomentFrame &frame = stack.back();
    bool pushed = false;
    if (frame.resistors != nullptr) {
      const size_t nres = frame.resistors->size();
      while (frame.next_idx < nres) {
        ParasiticResistor *resistor = (*frame.resistors)[frame.next_idx++];
        ParasiticNode *onode = parasitics_->otherNode(resistor, frame.node);
        // Skip self-loop resistors with identical from/to nodes.
        if (onode != frame.node
            && resistor != frame.from_res
            && !isVisited(onode)
            && !isLoopResistor(resistor)) {
          double r = parasitics_->value(resistor);
          double r_volt = r * current(resistor);
          double onode_volt = frame.from_volt - r_volt;
          setMoment(onode, onode_volt, moment_index);
          debugPrint(debug_, "parasitic_reduce", 3, " moment {} {} {:.3g}",
                     parasitics_->name(onode),
                     moment_index,
                     onode_volt);
          stack.push_back(makeFrame(onode, onode_volt, resistor));
          pushed = true;
          break;
        }
      }
    }
    if (!pushed) {
      leave(frame.node);
      stack.pop_back();
    }
  }
}

double
ReduceToPiPoleResidue2::moment(ParasiticNode *node,
                               int moment_index)
{
  // Zero'th moments are all 1.
  if (moment_index == 0)
    return 1.0;
  else {
    ParasiticNodeValueMap &map = moments_[moment_index];
    return map[node];
  }
}

void
ReduceToPiPoleResidue2::setMoment(ParasiticNode *node,
                                  double moment,
                                  int moment_index)
{
  // Zero'th moments are all 1.
  if (moment_index > 0) {
    ParasiticNodeValueMap &map = moments_[moment_index];
    map[node] = moment;
  }
}

double
ReduceToPiPoleResidue2::current(ParasiticResistor *res)
{
  return currents_[res];
}

void
ReduceToPiPoleResidue2::setCurrent(ParasiticResistor *res,
                                   double i)
{
  currents_[res] = i;
}

void
ReduceToPiPoleResidue2::findPolesResidues(Parasitic *pi_pole_residue,
                                          const Pin *,
                                          const Pin *load_pin,
                                          ParasiticNode *load_node)
{
  double m1 = moment(load_node, 1);
  double m2 = moment(load_node, 2);
  double m3 = moment(load_node, 3);
  double p1 = -m2 / m3;
  double p2 = p1 * (1.0 /  m1 - m1 / m2) / (m1 / m2 - m2 / m3);
  if (p1 <= 0.0
      || p2 <= 0.0
      // Coincident poles.  Not handled by delay calculator.
      || p1 == p2
      || m1 / m2 == m2 / m3) {
    double p1 = -1.0 / m1;
    double k1 = 1.0;
    debugPrint(debug_, "parasitic_reduce", 3, " load {} p1={:.3g} k1={:.3g}",
               network_->pathName(load_pin), p1, k1);
    ComplexFloatSeq *poles = new ComplexFloatSeq(1);
    ComplexFloatSeq *residues = new ComplexFloatSeq(1);
    (*poles)[0] = ComplexFloat(p1, 0.0);
    (*residues)[0] = ComplexFloat(k1, 0.0);
    parasitics_->setPoleResidue(pi_pole_residue, load_pin, poles, residues);
  }
  else {
    double k1 = p1 * p1 * (1.0 + m1 * p2) / (p1 - p2);
    double k2 = -p2 * p2 * (1.0 + m1 * p1) / (p1 - p2);
    if (k1 < 0.0 && k2 > 0.0) {
      // Swap p1 and p2.
      double p = p2, k = k2;
      p2 = p1;
      k2 = k1;
      p1 = p;
      k1 = k;
    }
    debugPrint(debug_, "parasitic_reduce", 3,
               " load {} p1={:.3g} p2={:.3g} k1={:.3g} k2={:.3g}",
               network_->pathName(load_pin), p1, p2, k1, k2);

    ComplexFloatSeq *poles = new ComplexFloatSeq(2);
    ComplexFloatSeq *residues = new ComplexFloatSeq(2);
    (*poles)[0] = ComplexFloat(p1, 0.0);
    (*residues)[0] = ComplexFloat(k1, 0.0);
    (*poles)[1] = ComplexFloat(p2, 0.0);
    (*residues)[1] = ComplexFloat(k2, 0.0);
    parasitics_->setPoleResidue(pi_pole_residue, load_pin, poles, residues);
  }
}

} // namespace sta
