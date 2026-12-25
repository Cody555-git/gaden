/*--------------------------------------------------------------------------------
 * Pkg for playing the simulation results of the "filament_simulator" pkg.
 * It allows to run on real time, and provide services to simulated sensors (gas, wind)
 * It supports loading several simulations at a time, which allows multiple gas sources and gas types
 * It also generates a point cloud representing the gas concentration [ppm] on the 3D environment
 --------------------------------------------------------------------------------*/
#define GADEN_LOGGER_ID "GadenPlayer"
#include <gaden_common/Utils.hpp>

#include <chrono>
#include <cmath>

#include "gaden/core/Assertions.hpp"
#include "gaden/internal/MathUtils.hpp"
#include "gaden/internal/PathUtils.hpp"
#include "gaden/internal/Time.hpp"
#include "simulation_player.h"
#include <gaden_common/Visualization.hpp>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    std::shared_ptr<Player> player = std::make_shared<Player>();

    player->run();

    return 0;
}

Player::Player()
    : rclcpp::Node("gaden_player")
{}

//--------------- SERVICES CALLBACKS----------------------//

gaden_msgs::msg::GasInCell Player::GetAllGasesSingleCell(float x, float y, float z, const std::vector<gaden::GasType>& gas_types)
{
    std::map<gaden::GasType, float> concentrations = Scene->SampleConcentrations(gaden::Vector3(x, y, z));

    // Configure Response
    gaden_msgs::msg::GasInCell response;
    for (int i = 0; i < gas_types.size(); i++)
    {
        float conc = concentrations.at(gas_types.at(i));
        response.concentration.push_back(conc);
    }

    return response;
}

bool Player::GetGasValue_srv(gaden_msgs::srv::GasPosition::Request::SharedPtr req, gaden_msgs::srv::GasPosition::Response::SharedPtr res)
{
    std::vector<gaden::GasType> gasTypes = Scene->GetGasTypes();
    std::vector<std::string> gasNames;

    for (int i = 0; i < gasTypes.size(); i++)
        gasNames.push_back(gaden::to_string(gasTypes.at(i)));

    res->gas_type = gasNames;

    for (int i = 0; i < req->x.size(); i++)
        res->positions.push_back(GetAllGasesSingleCell(req->x[i], req->y[i], req->z[i], gasTypes));

    return true;
}

bool Player::GetWindValue_srv(gaden_msgs::srv::WindPosition::Request::SharedPtr req, gaden_msgs::srv::WindPosition::Response::SharedPtr res)
{
    // Since the wind fields are identical among different instances, return just the information from instance[0]
    for (int i = 0; i < req->x.size(); i++)
    {
        gaden::Vector3 windVec = Scene->SampleWind(gaden::Vector3{req->x[i], req->y[i], req->z[i]});
        res->u.push_back(windVec.x);
        res->v.push_back(windVec.y);
        res->w.push_back(windVec.z);
    }
    return true;
}

//------------------------ MAIN --------------------------//
void Player::run()
{
    // if there is a gaden project directory, we will just parse those files instead of reading everything from ROS params
    std::filesystem::path projectPath = declare_parameter<std::string>("projectPath", "");
    GadenUtils::LoadProject(projectPath, gadenProject);

    environmentConfig = std::make_shared<gaden::EnvironmentConfiguration>();

    // Read Node Parameters
    if (gadenProject)
        loadGadenProject();
    else
        loadNodeParameters();

    // Init variables
    initSimulations();
    rclcpp::Time time_last_loaded_file = now();
    srand(time(NULL)); // initialize random seed

    // Services offered
    auto serviceGas = create_service<gaden_msgs::srv::GasPosition>(
        "odor_value", std::bind(&Player::GetGasValue_srv, this, std::placeholders::_1, std::placeholders::_2));
    auto serviceWind = create_service<gaden_msgs::srv::WindPosition>(
        "wind_value", std::bind(&Player::GetWindValue_srv, this, std::placeholders::_1, std::placeholders::_2));

    // Loop: wait for a request, at most 1 ms (wall). It was a fixed 100 Hz loop on the wall clock that played at most one frame per
    // turn: above 10 times real time the playback fell behind the simulator (at 20 times: 4 frames per simulated second instead of
    // 10) and a sensor waited up to 10 ms, 0.2 simulated seconds, for its answer (osl, 2026-12-25).
    auto shared_this = shared_from_this();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(shared_this);

    // playback frequency
    float player_freq = declare_parameter<float>("player_freq", 1); // Hz
    GADEN_INFO("player_freq {:.2f} Hz", player_freq);
    // Advance on the node clock (sim time when use_sim_time is set), not the wall clock, so that the playback keeps step with a
    // simulator running faster or slower than real time (osl, 2026-11-17; was gaden::Utils::Time::Countdown on the wall clock).
    // A step is due every 1 / player_freq s of node time, and every step that is due is played; only when the clock starts, goes back
    // or jumps by more than 50 steps does the playback restart its step grid from now instead of catching up (5 steps until
    // 2026-12-25: at 20 times real time a delay of 25 ms was enough to lose them for good).
    // sync_to_clock (default false): the frame is a function of the node clock alone, first frame + floor(clock * player_freq), whenever
    // this node came up. With a simulator whose clock starts at 0, the gas at simulated time t is then the same in every run.
    const rclcpp::Duration period = rclcpp::Duration::from_seconds(1.0 / player_freq);

    const bool sync_to_clock = declare_parameter<bool>("sync_to_clock", false);
    int64_t played = 0; // frames after the first one (sync_to_clock)

    // load the first timestep immediately
    Scene->AdvanceTimestep();
    time_last_loaded_file = now();

    while (rclcpp::ok())
    {
        rclcpp::Time t = now();
        bool advanced = false;
        if (sync_to_clock)
        {
            const int64_t due = static_cast<int64_t>(std::floor(t.seconds() * player_freq + 1e-6));
            for (; played < due; played++, advanced = true)
                Scene->AdvanceTimestep();
        }
        else if (time_last_loaded_file.nanoseconds() == 0 || t < time_last_loaded_file || t - time_last_loaded_file > period * 50.0)
            time_last_loaded_file = t; // clock started, jumped or went back: no catch-up
        else
        {
            for (; t - time_last_loaded_file >= period; time_last_loaded_file = time_last_loaded_file + period, advanced = true)
                Scene->AdvanceTimestep();
        }

        if (advanced)
            displayCurrentGasDistribution(); // Rviz visualization

        // Answer requests as they come. This allows sensors to have higher sampling rates than the simulation update
        executor.spin_once(std::chrono::milliseconds(1));
    }
}

// Load Node parameters
void Player::loadNodeParameters()
{
    GadenUtils::OldProjectWarning();

    // Number of simulators to load (For simulating multiple gases and multiple sources)
    int num_simulators = declare_parameter<int>("num_simulators", 1);

    GADEN_INFO("num_simulators: {}", num_simulators);

    // FilePath for simulated data
    playbackMetadata.params.resize(num_simulators);
    GADEN_VERIFY(num_simulators >= 1, "Must have at least one simulation to play back!");
    int initial_iteration = declare_parameter<int>("initial_iteration", 1);

    for (int i = 0; i < num_simulators; i++)
    {
        // Get location of simulation data for instance (i)
        std::string paramName = fmt::format("simulation_data_{}", i);
        playbackMetadata.params[i].resultsDirectory = declare_parameter<std::string>(paramName.c_str(), "");
        playbackMetadata.params[i].startIteration = initial_iteration;
        GADEN_INFO("simulation_data_{}: {}", i, playbackMetadata.params[i].resultsDirectory);
    }

    playbackMetadata.gasDisplayColors.resize(num_simulators);
    for (int i = 0; i < num_simulators; i++)
    {
        // Get location of simulation data for instance (i)
        std::string paramName = fmt::format("gas_display_color_{}", i);
        auto colorAsVec = declare_parameter<std::vector<float>>(paramName.c_str(), {0, 1, 0});
        playbackMetadata.gasDisplayColors.at(i).r = colorAsVec.at(0);
        playbackMetadata.gasDisplayColors.at(i).g = colorAsVec.at(1);
        playbackMetadata.gasDisplayColors.at(i).b = colorAsVec.at(2);
        playbackMetadata.gasDisplayColors.at(i).a = 1;
    }

    // Initial iteration
    std::filesystem::path occupancyFile = declare_parameter<std::string>("occupancyFile", "");
    GADEN_CHECK_RESULT(environmentConfig->environment.ReadFromFile(occupancyFile));

    // Loop
    playbackMetadata.loop.loop = declare_parameter<bool>("allow_looping", false);
    playbackMetadata.loop.from = declare_parameter<int>("loop_from_iteration", 1);
    playbackMetadata.loop.to = declare_parameter<int>("loop_to_iteration", 1);
}

void Player::loadGadenProject()
{
    std::string playbackID = declare_parameter<std::string>("playbackID", "");
    try
    {
        playbackMetadata = gadenProject->GetPlaybackScene(playbackID);
        playbackMetadata.gasDisplayColors.resize(playbackMetadata.gasDisplayColors.size());

        std::filesystem::path occupancyFile = gadenProject->rootDirectory / "OccupancyGrid3D.csv";
        GADEN_CHECK_RESULT(environmentConfig->environment.ReadFromFile(occupancyFile));
    }
    catch (std::exception const& e)
    {
        GADEN_ERROR("Could not find a playback configuration with the name '{}'", playbackID);
        GADEN_TERMINATE;
    }
}

void Player::initSimulations()
{
    // Find the wind files
    // We only need to find them once, since the wind is assumed to be identical for all simulation instances
    std::filesystem::path pathOldProjects = playbackMetadata.params.at(0).resultsDirectory / "wind";                                           // in projects generated pre-3.0 the wind is in a subdirectory of gas_simulations
    std::filesystem::path pathNewProjects = playbackMetadata.params.at(0).resultsDirectory.parent_path().parent_path().parent_path() / "wind"; // in projects generated post-3.0 the wind is in a subdirectory of the environment configuration, above gas_simulations
    std::vector<std::filesystem::path> windFiles;
    GADEN_INFO("Looking for wind files in:\n"
               "\t-'{}'\n"
               "\t-'{}'",
               pathNewProjects, pathOldProjects);

    if (std::filesystem::exists(pathNewProjects))
    {
        GADEN_INFO("Found wind files at '{}'", pathNewProjects);
        windFiles = gaden::paths::GetAllFilesInDirectory(pathNewProjects);
    }
    else if (std::filesystem::exists(pathOldProjects))
    {
        GADEN_INFO("Found wind files at '{}'", pathOldProjects);
        windFiles = gaden::paths::GetAllFilesInDirectory(pathOldProjects);
    }
    else
    {
        GADEN_ERROR("Could not find wind files!");
        GADEN_TERMINATE;
    }

    environmentConfig->windSequence.Initialize(windFiles, environmentConfig->environment.numCells(), {});
    Scene.emplace(playbackMetadata, environmentConfig);
}

// Display in RVIZ the gas distribution
void Player::displayCurrentGasDistribution()
{
    if (!sourceMarkerPub)
    {
        sourceMarkerPub = create_publisher<visualization_msgs::msg::MarkerArray>("source_visualization", 1);
        gasMarkerPub = create_publisher<visualization_msgs::msg::Marker>("Gas_Distribution", 1);
    }

    visualization_msgs::msg::Marker gasMarker;
    {
        gasMarker.header.frame_id = "map";
        gasMarker.header.stamp = now();
        gasMarker.ns = "Gas_Dispersion";
        gasMarker.action = visualization_msgs::msg::Marker::ADD;
        gasMarker.type = visualization_msgs::msg::Marker::POINTS; // Marker type
        gasMarker.id = 0;                                         // One marker with multiple points.
        gasMarker.scale.x = 0.035;
        gasMarker.scale.y = 0.035;
        gasMarker.scale.z = 0.035;
    }

    visualization_msgs::msg::MarkerArray sourceMarkerArray;

    // The particles are only for RViz and cost more than everything else here: not made when nobody looks (osl, 2026-12-25)
    const bool show_gas = gasMarkerPub->get_subscription_count() > 0;

    const auto& simulations = Scene->GetSimulations();
    for (int i = 0; i < simulations.size(); i++)
    {
        gaden::PlaybackSimulation::Mode mode = As<gaden::PlaybackSimulation>(simulations[i])->GetMode();
        size_t count = 0;

        // fill the gas marker, depending on whether it's a filament list simulation or a concentration map simulation
        if (!show_gas)
        {
        }
        else if (mode == gaden::PlaybackSimulation::Mode::Filaments)
        {
            auto const& filaments = simulations[i]->GetFilaments();
            count = FillMarkerArray(gasMarker.points, filaments);
        }
        else if (mode == gaden::PlaybackSimulation::Mode::Concentration)
        {
            count = FillMarkerArrayConcentrations(gasMarker.points, simulations[i]);
        }

        // add the gas colors
        for (size_t pointIdx = 0; pointIdx < count; pointIdx++)
            gasMarker.colors.push_back(GadenUtils::toRosColor(Scene->GetColors().at(i)));

        // source marker
        visualization_msgs::msg::Marker sourceMarker = GadenUtils::MarkerSourcePosition(this, *simulations[i]);
        sourceMarker.id = i;
        sourceMarkerArray.markers.push_back(sourceMarker);
    }

    // Display particles
    if (show_gas)
        gasMarkerPub->publish(gasMarker);
    sourceMarkerPub->publish(sourceMarkerArray);
}

//==================================== SIM_OBJ ==============================//

size_t Player::FillMarkerArray(std::vector<geometry_msgs::msg::Point>& points, std::vector<gaden::Filament> const& filaments)
{
    size_t count = 0;
    for (auto it = filaments.begin(); it != filaments.end(); it++)
    {
        const gaden::Filament& filament = *it;
        for (int i = 0; i < 3; i++)
        {
            geometry_msgs::msg::Point p; // Location of point
            float distance = filament.sigma / 100;
            p.x = (filament.position.x) + gaden::uniformRandom(-distance, distance);
            p.y = (filament.position.y) + gaden::uniformRandom(-distance, distance);
            p.z = (filament.position.z) + gaden::uniformRandom(-distance, distance);

            // Add particle marker
            points.push_back(p);
            count++;
        }
    }
    return count;
}

size_t Player::FillMarkerArrayConcentrations(std::vector<geometry_msgs::msg::Point>& points, const std::shared_ptr<gaden::Simulation> sim)
{
    size_t count = 0;
    auto const& env = sim->config->environment;

#pragma omp parallel for
    for (size_t i = 0; i < env.numCells(); i++)
    {
        gaden::Vector3 point = env.coordsOfCellCenter(env.indicesFrom1D(i));
        float conc = sim->SampleConcentration(point);
        for (size_t n = 0; n < std::round(conc * 0.1); n++)
        {
            geometry_msgs::msg::Point p; // Location of point
            p.x = point.x + gaden::uniformRandom(-env.description.cellSize, env.description.cellSize);
            p.y = point.y + gaden::uniformRandom(-env.description.cellSize, env.description.cellSize);
            p.z = point.z + gaden::uniformRandom(-env.description.cellSize, env.description.cellSize);

#pragma omp critical
            {
                points.push_back(p);
                count++;
            }
        }
    }
    return count;
}
