#define BOOST_TEST_MODULE "RegistrationLoggingTest"

#include <boost/test/unit_test.hpp>
#include <slam3d/core/Mapper.hpp>
#include <slam3d/graph/boost/BoostGraph.hpp>

#include <map>
#include <sstream>

#include "PointCloudSensor.hpp"
#include "Common.hpp"

using namespace slam3d;

typedef std::map<std::string, std::string> Fields;

// Keeps the fields of the lines about matches
class MatchLogger : public Logger
{
public:
	MatchLogger() : Logger(Clock()) {}
	void message(LOG_LEVEL lvl, const std::string& text) override
	{
		if(text.compare(0, 7, "Match: ") != 0)
			return;
		Fields fields;
		std::istringstream words(text.substr(7));
		for(std::string word; words >> word;)
			fields[word.substr(0, word.find('='))] = word.substr(word.find('=') + 1);
		matches.push_back(fields);
	}
	std::vector<Fields> matches;
};

Transform readPose(const std::string& text)
{
	std::istringstream in(text);
	double v[7];
	for(double& value : v)
	{
		in >> value;
		in.ignore(1);
	}
	Transform tf = Transform::Identity();
	tf.translation() = Eigen::Vector3d(v[0], v[1], v[2]);
	tf.linear() = Eigen::Quaterniond(v[6], v[3], v[4], v[5]).toRotationMatrix();
	return tf;
}

struct Fixture
{
	MatchLogger logger;
	MeasurementStorage storage;
	BoostGraph graph;
	Mapper mapper;
	PointCloudSensor sensor;
	RegistrationParameters config;
	PointCloud::Ptr walls;
	Transform sensor_pose;

	Fixture() : graph(&logger, &storage), mapper(&graph, &logger), sensor("scanner", &logger), walls(new PointCloud)
	{
		mapper.registerSensor(&sensor);
		sensor.setMinPoseDistance(0.01, 0.01);
		config.point_cloud_density = 0;
		setParameters();

		// Three perpendicular walls
		for(int a = 0; a < 20; ++a)
		{
			for(int b = 0; b < 20; ++b)
			{
				const float u = 0.25f * a;
				const float v = 0.25f * b;
				walls->push_back(PointType(u, v, 0));
				walls->push_back(PointType(u, 0, v));
				walls->push_back(PointType(0, u, v));
			}
		}
		// Turned and moved, so that a mix-up of sensor and robot frame shows
		sensor_pose = Eigen::Translation3d(0.3, 0.1, 0.5) * Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ());
	}

	void setParameters()
	{
		sensor.setRegistrationParameters(config, false);
		sensor.setRegistrationParameters(config, true);
	}

	// Scan of the walls from the given robot pose
	Measurement::Ptr scan(const Transform& robot)
	{
		return Measurement::Ptr(new PointCloudMeasurement(
			slam3d::transform(walls, (robot * sensor_pose).inverse()), "robot", sensor.getName(), sensor_pose));
	}
};

BOOST_FIXTURE_TEST_CASE(sequential_and_loop, Fixture)
{
	const Transform start = Transform::Identity();
	const Transform truth(Eigen::Translation3d(0.06, -0.03, 0.02) * Eigen::AngleAxisd(0.02, Eigen::Vector3d::UnitZ()));
	const Transform odometry(Eigen::Translation3d(0.05, 0, 0));

	BOOST_REQUIRE(sensor.addMeasurement(scan(start), start));
	BOOST_CHECK(logger.matches.empty());
	BOOST_REQUIRE(sensor.addMeasurement(scan(truth), odometry));
	BOOST_REQUIRE_EQUAL(logger.matches.size(), 1);
	const VertexObjectList vertices = graph.getVertices({sensor.getName()});
	BOOST_REQUIRE_EQUAL(vertices.size(), 2);

	Fields match = logger.matches[0];
	BOOST_CHECK_EQUAL(match["type"], "sequential");
	BOOST_CHECK_EQUAL(match["source"], std::to_string(vertices[0].index));
	BOOST_CHECK_EQUAL(match["target"], std::to_string(vertices[1].index));
	BOOST_CHECK_EQUAL(match["accepted"], "1");
	BOOST_CHECK_EQUAL(match["stage"], "fine");
	BOOST_CHECK_EQUAL(match["coarse_score"], "nan");
	BOOST_CHECK_LT(std::stod(match["fine_score"]), 0.01);
	BOOST_CHECK(readPose(match["guess"]).isApprox(odometry, 1e-6));
	BOOST_CHECK_SMALL((readPose(match["result"]).translation() - truth.translation()).norm(), 0.01);

	// The logged result is the constraint in the graph
	const EdgeObject edge = graph.getEdge(vertices[0].index, vertices[1].index, sensor.getName());
	const Transform constraint = boost::dynamic_pointer_cast<SE3Constraint>(edge.constraint)->getRelativePose();
	BOOST_CHECK(readPose(match["result"]).isApprox(constraint, 1e-6));

	// The same pair as a loop, with a coarse and a fine registration
	graph.removeConstraint(vertices[0].index, vertices[1].index, sensor.getName());
	sensor.setPatchBuildingRange(0);
	sensor.link(vertices[0].index, vertices[1].index, odometry);
	BOOST_REQUIRE_EQUAL(logger.matches.size(), 2);
	match = logger.matches[1];
	BOOST_CHECK_EQUAL(match["type"], "loop");
	BOOST_CHECK_EQUAL(match["accepted"], "1");
	BOOST_CHECK_EQUAL(match["stage"], "fine");
	BOOST_CHECK_LT(std::stod(match["coarse_score"]), 0.01);
	BOOST_CHECK_SMALL((readPose(match["result"]).translation() - truth.translation()).norm(), 0.01);
}

BOOST_FIXTURE_TEST_CASE(rejected, Fixture)
{
	const Transform start = Transform::Identity();
	const Transform truth(Eigen::Translation3d(0.06, -0.03, 0.02));
	const Transform odometry(Eigen::Translation3d(0.02, 0, 0));

	// Too far from the guess: the result is still there
	config.max_translation = 0.01;
	setParameters();
	BOOST_REQUIRE(sensor.addMeasurement(scan(start), start));
	BOOST_REQUIRE(sensor.addMeasurement(scan(truth), odometry));
	BOOST_REQUIRE_EQUAL(logger.matches.size(), 1);
	Fields match = logger.matches[0];
	BOOST_CHECK_EQUAL(match["accepted"], "0");
	BOOST_CHECK_EQUAL(match["stage"], "fine");
	BOOST_CHECK_SMALL((readPose(match["result"]).translation() - truth.translation()).norm(), 0.01);

	// A loop that already fails in the coarse registration
	const VertexObjectList vertices = graph.getVertices({sensor.getName()});
	sensor.setPatchBuildingRange(0);
	sensor.link(vertices[0].index, vertices[1].index, odometry);
	BOOST_REQUIRE_EQUAL(logger.matches.size(), 2);
	match = logger.matches[1];
	BOOST_CHECK_EQUAL(match["type"], "loop");
	BOOST_CHECK_EQUAL(match["accepted"], "0");
	BOOST_CHECK_EQUAL(match["stage"], "coarse");
	BOOST_CHECK_EQUAL(match["fine_score"], "nan");
	BOOST_CHECK_SMALL((readPose(match["result"]).translation() - truth.translation()).norm(), 0.01);

	// Too few points: no registration, so no result
	config.point_cloud_density = 100;
	setParameters();
	sensor.link(vertices[0].index, vertices[1].index, odometry);
	BOOST_REQUIRE_EQUAL(logger.matches.size(), 3);
	match = logger.matches[2];
	BOOST_CHECK_EQUAL(match["accepted"], "0");
	BOOST_CHECK_EQUAL(match["result"], "none");
	BOOST_CHECK_EQUAL(match["coarse_score"], "nan");
}
