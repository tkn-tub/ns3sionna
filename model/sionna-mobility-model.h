/*
 * Copyright (c) 2024 Yannik Pilz
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Yannik Pilz <y.pilz@campus.tu-berlin.de>
 */

#ifndef SIONNA_MOBILITY_MODEL_H
#define SIONNA_MOBILITY_MODEL_H

#include "ns3/mobility-model.h"
#include "ns3/nstime.h"
#include "ns3/ptr.h"
#include "ns3/random-variable-stream.h"

#include <utility>
#include <vector>

namespace ns3
{

/**
 * The mobility models available in ns3sionna:
 * - constant position
 * - random walk
 * - waypoint (predefined polyline path, simulated server-side)
 *
 * Note: mobility is simulated inside Sionna and propagated back no ns3.
 */
class SionnaMobilityModel : public MobilityModel
{
    public:
        static TypeId GetTypeId();

        SionnaMobilityModel();
        ~SionnaMobilityModel() override;

        enum Model
        {
            MODEL_CONSTANT_POSITION,
            MODEL_RANDOM_WALK,
            MODEL_WAYPOINT
        };

        enum Mode
        {
            MODE_WALL,
            MODE_DISTANCE,
            MODE_TIME
        };

        std::string GetModel() const;

        std::string GetMode() const;

        bool GetModeWall() const;

        double GetModeDistance() const;

        Time GetModeTime() const;

        Ptr<RandomVariableStream> GetSpeed() const;

        Ptr<RandomVariableStream> GetDirection() const;

        // --- waypoint mobility (MODEL_WAYPOINT) --- //
        // Append a waypoint (position + pause [s] upon arrival). The first
        // waypoint appended is the start position at t=0; its pause is ignored.
        // After the last waypoint the node stays put. The motion is fully
        // deterministic (no RNG) and simulated server-side.
        void AddWaypoint(const Vector& position, double pauseSeconds);

        void SetWaypointSpeed(double speed);

        double GetWaypointSpeed() const;

        const std::vector<std::pair<Vector, double>>& GetWaypoints() const;

    private:
        Vector DoGetPosition() const override;

        void DoSetPosition(const Vector& position) override;

        Vector DoGetVelocity() const override;

        Model m_model;
        Vector m_position;
        Mode m_mode;
        bool m_modeWall;
        double m_modeDistance;
        Time m_modeTime;
        Ptr<RandomVariableStream> m_speed;
        Ptr<RandomVariableStream> m_direction;
        // Waypoint model state (only used when m_model == MODEL_WAYPOINT).
        std::vector<std::pair<Vector, double>> m_waypoints;
        double m_waypointSpeed{1.0};
};

} // namespace ns3

#endif // SIONNA_MOBILITY_MODEL_H