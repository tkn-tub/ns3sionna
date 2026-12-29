/*
 * Copyright (c) 2024 Yannik Pilz
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Yannik Pilz <y.pilz@campus.tu-berlin.de>
 */

#include "sionna-mobility-model.h"

#include "ns3/double.h"
#include "ns3/boolean.h"
#include "ns3/enum.h"
#include "ns3/log.h"
#include "ns3/pointer.h"
#include "ns3/string.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("SionnaMobilityModel");

NS_OBJECT_ENSURE_REGISTERED(SionnaMobilityModel);

TypeId
SionnaMobilityModel::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::SionnaMobilityModel")
            .SetParent<MobilityModel>()
            .SetGroupName("Mobility")
            .AddConstructor<SionnaMobilityModel>()
            .AddAttribute("Model",
                          "The model indicates whether ConstantPositionMobilityModel, "
                          "RandomWalk2dMobilityModel or a predefined waypoint path is used",
                          EnumValue(SionnaMobilityModel::MODEL_CONSTANT_POSITION),
                          MakeEnumAccessor(&SionnaMobilityModel::m_model),
                          MakeEnumChecker(SionnaMobilityModel::MODEL_CONSTANT_POSITION,
                                          "Constant Position",
                                          SionnaMobilityModel::MODEL_RANDOM_WALK,
                                          "Random Walk",
                                          SionnaMobilityModel::MODEL_WAYPOINT,
                                          "Waypoint"))
            .AddAttribute("WaypointSpeed",
                          "Constant travel speed [m/s] for the waypoint model (must be > 0).",
                          DoubleValue(1.0),
                          MakeDoubleAccessor(&SionnaMobilityModel::m_waypointSpeed),
                          MakeDoubleChecker<double>())
            .AddAttribute("Mode",
                          "The mode indicates the condition used to "
                          "change the current speed and direction",
                          EnumValue(SionnaMobilityModel::MODE_WALL),
                          MakeEnumAccessor(&SionnaMobilityModel::m_mode),
                          MakeEnumChecker(SionnaMobilityModel::MODE_WALL,
                                          "Wall",
                                          SionnaMobilityModel::MODE_DISTANCE,
                                          "Distance",
                                          SionnaMobilityModel::MODE_TIME,
                                          "Time"))
            .AddAttribute("Wall",
                          "Change current direction and speed after hitting an obstacle (e.g. wall).",
                          BooleanValue(true),
                          MakeBooleanAccessor(&SionnaMobilityModel::m_modeWall),
                          MakeBooleanChecker())
            .AddAttribute("Time",
                          "Change current direction and speed after moving for this delay.",
                          TimeValue(Seconds(1.0)),
                          MakeTimeAccessor(&SionnaMobilityModel::m_modeTime),
                          MakeTimeChecker())
            .AddAttribute("Distance",
                          "Change current direction and speed after moving for this distance.",
                          DoubleValue(1.0),
                          MakeDoubleAccessor(&SionnaMobilityModel::m_modeDistance),
                          MakeDoubleChecker<double>())
            .AddAttribute("Speed",
                          "A random variable used to pick the speed (m/s).",
                          StringValue("ns3::UniformRandomVariable[Min=2.0|Max=4.0]"),
                          MakePointerAccessor(&SionnaMobilityModel::m_speed),
                          MakePointerChecker<RandomVariableStream>())
            .AddAttribute("Direction",
                          "A random variable used to pick the direction (radians).",
                          StringValue("ns3::UniformRandomVariable[Min=0.0|Max=6.283184]"),
                          MakePointerAccessor(&SionnaMobilityModel::m_direction),
                          MakePointerChecker<RandomVariableStream>());
    return tid;
}

SionnaMobilityModel::SionnaMobilityModel()
{
}

SionnaMobilityModel::~SionnaMobilityModel()
{
}

std::string
SionnaMobilityModel::GetModel() const
{
    if (m_model == SionnaMobilityModel::MODEL_RANDOM_WALK)
    {
        return "Random Walk";
    }
    else if (m_model == SionnaMobilityModel::MODEL_WAYPOINT)
    {
        return "Waypoint";
    }
    else
    {
        return "Constant Position";
    }
}

std::string
SionnaMobilityModel::GetMode() const
{
    if (m_mode == SionnaMobilityModel::MODE_WALL)
    {
        return "Wall";
    } else if (m_mode == SionnaMobilityModel::MODE_TIME)
    {
        return "Time";
    }
    else
    {
        return "Distance";
    }
}

bool
SionnaMobilityModel::GetModeWall() const
{
    return m_modeWall;
}

double
SionnaMobilityModel::GetModeDistance() const
{
    return m_modeDistance;
}

Time
SionnaMobilityModel::GetModeTime() const
{
    return m_modeTime;
}

Ptr<RandomVariableStream>
SionnaMobilityModel::GetSpeed() const
{
    return m_speed;
}

Ptr<RandomVariableStream>
SionnaMobilityModel::GetDirection() const
{
    return m_direction;
}

void
SionnaMobilityModel::AddWaypoint(const Vector& position, double pauseSeconds)
{
    m_waypoints.emplace_back(position, pauseSeconds);
    // Keep the ns-3 position in sync with the start of the path so that
    // GetPosition() returns a meaningful value before the first CSI request.
    if (m_waypoints.size() == 1)
    {
        m_position = position;
    }
}

void
SionnaMobilityModel::SetWaypointSpeed(double speed)
{
    m_waypointSpeed = speed;
}

double
SionnaMobilityModel::GetWaypointSpeed() const
{
    return m_waypointSpeed;
}

const std::vector<std::pair<Vector, double>>&
SionnaMobilityModel::GetWaypoints() const
{
    return m_waypoints;
}

Vector
SionnaMobilityModel::DoGetPosition() const
{
    return m_position;
}

void
SionnaMobilityModel::DoSetPosition(const Vector& position)
{
    m_position = position;
}

Vector
SionnaMobilityModel::DoGetVelocity() const
{
    return Vector(0.0, 0.0, 0.0);
}

} // namespace ns3
