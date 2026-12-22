#include <slam3d/core/Solver.hpp>

#include <boost/test/unit_test.hpp>

using namespace slam3d;

void test_optimization(Solver* solver)
{	
	Transform pose(Eigen::Translation<double, 3>(0,0,0));

	VertexObject v1, v2, v3, v4;
	v1.index = 1; v1.correctedPose = pose; v1.fixed = true;
	v2.index = 2; v2.correctedPose = pose;
	v3.index = 3; v3.correctedPose = pose;
	v4.index = 4; v4.correctedPose = pose;

	Transform tf_1_2(Eigen::Translation<double, 3>(1,0,0));
	Transform tf_2_3(Eigen::Translation<double, 3>(0,1,0));
	Transform tf_3_1(Eigen::Translation<double, 3>(-0.8, -0.7, 0.1));
	Transform tf_3_4(Eigen::Translation<double, 3>(0, 1, 0));
	
	solver->addVertex(v1);
	solver->addVertex(v2);
	solver->addVertex(v3);
	BOOST_CHECK_THROW(solver->addVertex(v3), Solver::DuplicateVertex);

	SE3Constraint::Ptr c_1_2(new SE3Constraint("DummySensor", tf_1_2, Covariance<6>::Identity()));
	SE3Constraint::Ptr c_2_3(new SE3Constraint("DummySensor", tf_2_3, Covariance<6>::Identity()));
	SE3Constraint::Ptr c_3_1(new SE3Constraint("DummySensor", tf_3_1, Covariance<6>::Identity()));
	SE3Constraint::Ptr c_3_4(new SE3Constraint("DummySensor", tf_3_4, Covariance<6>::Identity()));

	solver->addEdge(1,2,c_1_2);
	solver->addEdge(2,3,c_2_3);
	solver->addEdge(3,1,c_3_1);

	BOOST_CHECK_THROW(solver->addEdge(1,4,c_1_2), Solver::BadEdge);

	BOOST_CHECK_NO_THROW(solver->saveGraph("graph_original.g2o"));

	solver->compute();
	IdPoseVector corr = solver->getCorrections();
	BOOST_CHECK_EQUAL(corr.size(), 3);

	solver->addVertex(v4);
	solver->addEdge(3,4,c_3_4);

	solver->compute();
	corr = solver->getCorrections();
	BOOST_CHECK_EQUAL(corr.size(), 4);

	BOOST_CHECK_NO_THROW(solver->saveGraph("graph_optimized.g2o"));
}
