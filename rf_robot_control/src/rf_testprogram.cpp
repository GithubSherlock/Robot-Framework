/// @file rf_testprogram.cpp
///
/// @author Tom Hattendorf
/// @date 27.10.21
///
/// @brief
///
/// rf_testprogram.cpp
/// rf_robot_control
///
/// Created by Tom Hattendorf on 27.10.21 for a project thesis at the
/// Institute of Automatic Control (IRT), Leibniz University Hannover.
///
///

#include "rf_robot_control/rf_testprogram.h"

namespace rf
{
	int good_item_number = 0, wrong_item_number = 0;
	// ###########################################
	// callbacks for the eol station
	// ###########################################
	void eolResultCB(const actionlib::SimpleClientGoalState &state,
					 const station_dummys::EolResultConstPtr &result,
					 int *result_ptr)
	{
		*result_ptr = result->eol_test_succeeded;
		//   ROS_INFO("Result CB called");
	}

	void eolActiveCB() {}

	void eolFeedbackCB(const station_dummys::EolFeedbackConstPtr &feedback)
	{
		//   std::cout << "feedback from EOL service is that " <<
		//   feedback->time_remaining
		//             << " s are remaining" << std::endl;
	}

	// ###########################################
	// callbacks for the laser station
	// ###########################################
	void laserResultCB(const actionlib::SimpleClientGoalState &state,
					   const station_dummys::LaserResultConstPtr &result,
					   int *result_ptr)
	{
		*result_ptr = result->laser_succeeded;
		//   ROS_INFO("Result CB called");
	}

	void laserActiveCB() {}

	void laserFeedbackCB(const station_dummys::LaserFeedbackConstPtr &feedback)
	{
		//   std::cout << "feedback from Laser service is that " <<
		//   feedback->time_remaining
		//             << " s are remaining" << std::endl;
	}
	// RFController ptpController(*m_pNodeHandle, RF_PTP_MOTION_GENERATOR_NAME);
	// RFController linController(*m_pNodeHandle, RF_LIN_MOTION_GENERATOR_NAME);
	// RFController mtcController(*m_pNodeHandle, RF_MTC_MOTION_GENERATOR_NAME);
	// RFPTP ptp(*m_pNodeHandle);
	// RFLIN lin(*m_pNodeHandle);
	// RFMTC mtc(*m_pNodeHandle);
	// RFGripper gripper(*m_pNodeHandle);
	// RFMTQR mtqr(*m_pNodeHandle);
	RFTestProgram::RFTestProgram(ros::NodeHandle &nodeHandle)
		: RFCommand(nodeHandle)
	{
		m_name = "TestProgram";
	}

	void RFTestProgram::DoGrasp(double x0, double y0, double z0)
	{
		RFController ptpController(*m_pNodeHandle, RF_PTP_MOTION_GENERATOR_NAME);
		RFController linController(*m_pNodeHandle, RF_LIN_MOTION_GENERATOR_NAME);
		RFController mtcController(*m_pNodeHandle, RF_MTC_MOTION_GENERATOR_NAME);
		RFPTP ptp(*m_pNodeHandle);
		RFLIN lin(*m_pNodeHandle);
		RFMTC mtc(*m_pNodeHandle);
		RFGripper gripper(*m_pNodeHandle);
		RFMTQR mtqr(*m_pNodeHandle);

		lin.moveRelativeToPoint(x0, y0, 0);
		lin.moveRelativeToPoint(0, 0, z0);
		gripper.grasp(0.02, 0.10, 20);
		lin.moveRelativeToPoint(0, 0, -0.1);
	}

	void RFTestProgram::UnGrasp(double x1, double y1, double z1, double winkel_z)
	{
		RFController ptpController(*m_pNodeHandle, RF_PTP_MOTION_GENERATOR_NAME);
		RFController linController(*m_pNodeHandle, RF_LIN_MOTION_GENERATOR_NAME);
		RFController mtcController(*m_pNodeHandle, RF_MTC_MOTION_GENERATOR_NAME);
		RFPTP ptp(*m_pNodeHandle);
		RFLIN lin(*m_pNodeHandle);
		RFMTC mtc(*m_pNodeHandle);
		RFGripper gripper(*m_pNodeHandle);
		RFMTQR mtqr(*m_pNodeHandle);

		lin.moveRelativeToPoint(x1, y1, 0);
		lin.moveRelativeToPoint(0, 0, z1);
		lin.moveRelativeToPoint(0, 0, 0, true, 0, 0, winkel_z);
		mtc.moveToContact(0, 0, 0.05, 5);
		gripper.open();
		lin.moveRelativeToPoint(0, 0, -0.05);
	}

	void RFTestProgram::QRTrack(double x2, double y2, double z2)
	{

		RFController ptpController(*m_pNodeHandle, RF_PTP_MOTION_GENERATOR_NAME);
		RFController linController(*m_pNodeHandle, RF_LIN_MOTION_GENERATOR_NAME);
		RFController mtcController(*m_pNodeHandle, RF_MTC_MOTION_GENERATOR_NAME);
		RFPTP ptp(*m_pNodeHandle);
		RFLIN lin(*m_pNodeHandle);
		RFMTC mtc(*m_pNodeHandle);
		RFGripper gripper(*m_pNodeHandle);
		RFMTQR mtqr(*m_pNodeHandle);
		ros::Duration(1.5).sleep();
		mtqr.CAMERA_REC();
		int qr_find = 0, qr_flag = 1;
		if (mtqr.get_camera_status() == true)
		{
			mtqr.EE_T_QR();
			lin.moveRelativeToPoint(mtqr.get_x_trans() + x2, mtqr.get_y_trans() + y2, mtqr.get_z_trans() + z2, true, 0, 0, mtqr.get_z_rotd());
			qr_find = 1;
		}
		// while (qr_find == 0)
		// {
		// 	ros::Duration(1).sleep();
		// mtqr.CAMERA_REC();
		// if (mtqr.get_camera_status() == true)
		// {
		// 	mtqr.EE_T_QR();
		// 	lin.moveRelativeToPoint(mtqr.get_x_trans() + x2, mtqr.get_y_trans() + y2, mtqr.get_z_trans() + z2, true, 0, 0, mtqr.get_z_rotd());
		// 	qr_find = 1;
		// }
		// else
		// {
		// 	switch (qr_flag)
		// 	{
		// 	case 1:
		// 		lin.moveRelativeToPoint(0.02, 0, 0);
		// 		ros::Duration(1).sleep();
		// 		if (mtqr.get_camera_status() == false)
		// 		{
		// 			qr_flag++;
		// 		}
		// 	case 2:
		// 		lin.moveRelativeToPoint(-0.04, 0, 0);
		// 		ros::Duration(1).sleep();
		// 		if (mtqr.get_camera_status() == false)
		// 		{
		// 			qr_flag++;
		// 		}
		// 	case 3:
		// 		lin.moveRelativeToPoint(0, 0.02, 0);
		// 		ros::Duration(1).sleep();
		// 		if (mtqr.get_camera_status() == false)
		// 		{
		// 			qr_flag++;
		// 		}
		// 	case 4:
		// 		lin.moveRelativeToPoint(0, -0.02, 0);
		// 		ros::Duration(1).sleep();
		// 		if (mtqr.get_camera_status() == false)
		// 		{
		// 			qr_flag++;
		// 		}
		// 	case 5:
		// 		throw "cannot find qr!";
		// 	}
		// }
		// }
	}

	int RFTestProgram::BauteilAusgabe(int i0, double put_x, double put_y, double put_z, double winkel_z)
	{
		RFController ptpController(*m_pNodeHandle, RF_PTP_MOTION_GENERATOR_NAME);
		RFController linController(*m_pNodeHandle, RF_LIN_MOTION_GENERATOR_NAME);
		RFController mtcController(*m_pNodeHandle, RF_MTC_MOTION_GENERATOR_NAME);
		RFPTP ptp(*m_pNodeHandle);
		RFLIN lin(*m_pNodeHandle);
		RFMTC mtc(*m_pNodeHandle);
		RFGripper gripper(*m_pNodeHandle);
		RFMTQR mtqr(*m_pNodeHandle);

		ptp.moveToPoint("Eingabestation", 2);
		ros::Duration(1).sleep();
		QRTrack(0, 0, -0.045);
		DoGrasp(0.01 + i0 * 0.065, 0.11, 0.03);
		ptp.moveToPoint("Laserstation", 2);
		QRTrack(0, 0, -0.1);
		UnGrasp(put_x, put_y, put_z, winkel_z);
		i0++;
		return i0;
	}
	void RFTestProgram::DruckButton()
	{
		RFController ptpController(*m_pNodeHandle, RF_PTP_MOTION_GENERATOR_NAME);
		RFController linController(*m_pNodeHandle, RF_LIN_MOTION_GENERATOR_NAME);
		RFController mtcController(*m_pNodeHandle, RF_MTC_MOTION_GENERATOR_NAME);
		RFPTP ptp(*m_pNodeHandle);
		RFLIN lin(*m_pNodeHandle);
		RFMTC mtc(*m_pNodeHandle);
		RFGripper gripper(*m_pNodeHandle);
		RFMTQR mtqr(*m_pNodeHandle);

		ptp.moveToPoint("Laserbotton", 2);
		QRTrack(0.0055, 0.07, -0.05);
		gripper.grasp(0.001, 0.1, 20);
		mtc.moveToContact(0.005, 0, 0.05, 20);
		lin.moveRelativeToPoint(0, 0, -0.05);
		gripper.open();
	}
	void RFTestProgram::EolDecision(int result_eol)
	{
		RFController ptpController(*m_pNodeHandle, RF_PTP_MOTION_GENERATOR_NAME);
		RFController linController(*m_pNodeHandle, RF_LIN_MOTION_GENERATOR_NAME);
		RFController mtcController(*m_pNodeHandle, RF_MTC_MOTION_GENERATOR_NAME);
		RFPTP ptp(*m_pNodeHandle);
		RFLIN lin(*m_pNodeHandle);
		RFMTC mtc(*m_pNodeHandle);
		RFGripper gripper(*m_pNodeHandle);
		RFMTQR mtqr(*m_pNodeHandle);
		if (result_eol == 2)
		{

			good_item_number++;
			//////////////////////////////////put in white plate
			ptp.moveToPoint("Flashstation", 2);
			lin.moveRelativeToPoint(0.235, 0.05, 0.06);
			// lin.moveRelativeToPoint(0, 0, 0.06);
			mtc.moveToContact(0, 0, 0.03, 20);
			gripper.open();
			lin.moveRelativeToPoint(0, 0, -0.05);
			lin.moveRelativeToPoint(0, -0.035, 0);
			gripper.grasp(0.001, 0.10, 20);
			mtc.moveToContact(0, 0, 0.063, 5);
			lin.moveRelativeToPoint(0, 0, -0.06);
			gripper.open();
			lin.moveRelativeToPoint(0, 0.035, 0);
			lin.moveRelativeToPoint(0, 0, 0.05);
			gripper.grasp(0.02, 0.10, 20);
			lin.moveRelativeToPoint(0, 0, -0.06);
			//////////////////////////////put passed part to station_succeeded part
			ptp.moveToPoint("Flashstation", 2);
			QRTrack(0, 0, -0.1);
			lin.moveRelativeToPoint(-0.065, 0.23, 0);
			for (int i = 1; i < good_item_number; i++)
			{
				lin.moveRelativeToPoint(0, 0.065, 0);
			}
			lin.moveRelativeToPoint(0, 0, 0.07);
			mtc.moveToContact(0, 0, 0.025, 20);
			gripper.open();
			lin.moveRelativeToPoint(0, 0, -0.05);
		}
		else if (result_eol == 1)
		{
			wrong_item_number++;
			///////////////////////////////////put passed part to station_failed part
			ptp.moveToPoint("Flashstation", 2);
			QRTrack(0, 0, -0.1);
			lin.moveRelativeToPoint(-0.065, 0.23, 0);
			lin.moveRelativeToPoint(0, 0.21, 0);
			for (int i = 1; i < wrong_item_number; i++)
			{
				lin.moveRelativeToPoint(0, 0.065, 0);
			}
			lin.moveRelativeToPoint(0, 0, 0.05);
			mtc.moveToContact(0, 0, 0.025, 20);
			gripper.open();
			lin.moveRelativeToPoint(0, 0, -0.05);
		}
	}

	RFTestProgram::~RFTestProgram()
	{
	}
	void RFTestProgram::execute()
	{
		RFController ptpController(*m_pNodeHandle, RF_PTP_MOTION_GENERATOR_NAME);
		RFController linController(*m_pNodeHandle, RF_LIN_MOTION_GENERATOR_NAME);
		RFController mtcController(*m_pNodeHandle, RF_MTC_MOTION_GENERATOR_NAME);
		RFPTP ptp(*m_pNodeHandle);
		RFLIN lin(*m_pNodeHandle);
		RFMTC mtc(*m_pNodeHandle);
		RFGripper gripper(*m_pNodeHandle);
		RFMTQR mtqr(*m_pNodeHandle);

		actionlib::SimpleActionClient<station_dummys::EolAction> ac_eol(
			"eol_test_station", true);

		actionlib::SimpleActionClient<station_dummys::LaserAction> ac_laser(
			"laser_station", true);

		ROS_INFO("Waiting for eol action server to start.");
		// wait for the action server to start
		ac_eol.waitForServer(ros::Duration(10.0)); // will wait for 10 s

		ROS_INFO("Waiting for laser action server to start.");
		// wait for the action server to start
		ac_laser.waitForServer(ros::Duration(10.0)); // will wait for 10 s

		ptp.moveToPoint("Home", 2);
		lin.setSpeed(0.5, 1.5);
		gripper.open();

		// // Perform Joint Motion to previously taught points
		// for (size_t i = 1; i <= 2; i++)
		// {
		// 	ptp.moveToPoint("P", i, 2);
		// }

		// // Perform a Gripper Motion
		// gripper.close();

		// lin.moveToPoint("P3");

		// ptp.moveToPoint("P4", 2);
		// lin.moveToPoint("P5");
		// gripper.open();

		// lin.moveToPoint("P4");
		// ptp.moveToPoint("P6", 2);

		// ptp.moveToPoint("Home", 2);

		// // Move to a relative point in EE frame, stop immediately if a force limit is exceeded. (if base frame is desired, set flag to false)
		// mtc.moveToContact(0, 0, 0.05, 15.0);	   // In z direction
		// mtc.moveToContact(0.05, 0, 0.05, 15.0);	   // In x and z direction
		// mtc.moveToContact(0.05, 0.05, 0.05, 15.0); // In x,y,z direction

		// ros::Duration(1).sleep();

		// // Move to a relative point in EE frame (if base frame is desired, set flag to false)
		// lin.moveRelativeToPoint(-0.05, 0, 0);
		// lin.moveRelativeToPoint(0, -0.05, 0);
		// lin.moveRelativeToPoint(0, 0, -0.05);

		// Automatisierungs Aufgabe

		// Transport des Bauteils von Eingabestation nach Laserstation
		// ####################################################################################################
		int i = 0;

		i = BauteilAusgabe(i, 0.05, 0.015, 0.05, 0);

		// Laser Prozess
		DruckButton();

		// dummy Laserstation
		ROS_INFO("Action server started, sending goal to laser.");
		station_dummys::LaserGoal laser_goal;
		laser_goal.new_esc_loaded = true;
		int result_laser = 0;
		int feedback_laser = 0;

		ac_laser.sendGoal(
			laser_goal, boost::bind(&laserResultCB, _1, _2, &result_laser),
			boost::bind(&laserActiveCB), boost::bind(&laserFeedbackCB, _1));

		// do whatever you want...#################################################################################
		//    the callback and the action server runs in the background!

		// weitere Bauteile in der Wartezeit des Servers Liefern
		i = BauteilAusgabe(i, 0.053, 0.016, 0.04, 1.5);
		// Ende der Aktionen in der Wartezeit

		//   checking if server finished
		//   if the server finished the result is > 0
		ros::Duration d(1.0);
		while (ros::ok() && result_laser == 0)
		{
			ROS_INFO("Laser Server is not finished yet ... waiting");
			d.sleep();
		}
		ROS_INFO("Laser Server succeeded with callback! answer is %i: ",
				 result_laser);
		// #########################################################################################################

		// Prüfung des Bauteils fertig, leifern nach Flashstation
		DruckButton();
		ros::Duration(3).sleep();
		ptp.moveToPoint("Laserstation", 2);
		QRTrack(0, 0, -0.04);
		DoGrasp(0.052, 0.02, 0.015);
		ptp.moveToPoint("Flashstation", 2);
		QRTrack(0, 0, -0.1);
		UnGrasp(0.053, -0.16, 0.03, 0);

		// Flashstation Eindrucken
		lin.moveRelativeToPoint(-0.14, 0, 0, true, 0, 0, -90);
		lin.moveRelativeToPoint(-0.07, -0.007, 0.092);
		gripper.grasp(0.01, 0.10, 20);
		lin.moveRelativeToPoint(0, 0.127, 0);
		gripper.open();

		//// ###################################
		////   ADVANCED EOL: How to send a goal and use the result and feedback via
		////   callbacks
		////   Comment in and out only the simple or advnaced version!
		//// ###########################################
		ROS_INFO("Action server started, sending goal to eol.");
		station_dummys::EolGoal goal_eol;
		goal_eol.new_esc_loaded = true;
		int result_eol = 0;

		ac_eol.sendGoal(goal_eol, boost::bind(&eolResultCB, _1, _2, &result_eol),
						boost::bind(&eolActiveCB), boost::bind(&eolFeedbackCB, _1));

		// do whatever you want...
		//    the callback and the action server runs in the background!
		// weitere Bauteile in der Wartezeit des Servers Liefern
		i = BauteilAusgabe(i, 0.055, 0.015, 0.07, 0);
		DruckButton();
		lin.moveRelativeToPoint(0, 0, -0.2);
		// Ende der Aktionen in der Wartezeit

		//   checking if server finished
		//   if the server finished the result is > 0

		ros::Duration e(1.0);
		while (ros::ok() && result_eol == 0)
		{
			ROS_INFO("EOL Server is not finished yet .... waiting");
			e.sleep();
		}
		ROS_INFO("EOL Server succeeded with callback! answer is %i: ", result_eol);

		// Flashstation ausziehen
		ptp.moveToPoint("Flashstation", 2);
		QRTrack(0, 0, -0.1);
		lin.moveRelativeToPoint(0, 0, 0, true, 0, 0, -90);
		lin.moveRelativeToPoint(0.095, 0.033, 0.082);
		gripper.grasp(0.01, 0.10, 20);
		lin.moveRelativeToPoint(0, -0.128, 0);
		gripper.open();
		lin.moveRelativeToPoint(0, 0, -0.05);
		// Bauteil abholen
		lin.moveRelativeToPoint(0, 0, 0, true, 0, 0, 90);
		lin.moveRelativeToPoint(0.068, -0.068, 0);
		lin.moveRelativeToPoint(0, 0, 0.018);
		lin.moveRelativeToPoint(0, 0, 0, true, 0, 29, 0);
		gripper.grasp(0.02, 0.10, 20);
		lin.moveRelativeToPoint(0, 0, -0.05);
		lin.moveRelativeToPoint(0, 0, 0, true, 0, -29, 0);

		// nach qualität des Bauteils dem entsprechenden Ziel liefern
		EolDecision(result_eol);

		lin.moveRelativeToPoint(0, 0, -0.2);
		DruckButton();
		ptp.moveToPoint("Laserstation", 2);
		QRTrack(0, 0, -0.1);
		DoGrasp(0.053, 0.016, 0.04);
		ptp.moveToPoint("Flashstation", 2);
		QRTrack(0, 0, -0.1);
		UnGrasp(0.053, -0.16, 0.03, 0);
		// Flashstation Eindrucken
		lin.moveRelativeToPoint(-0.14, 0, 0, true, 0, 0, -90);
		lin.moveRelativeToPoint(-0.07, -0.007, 0.092);
		gripper.grasp(0.01, 0.10, 20);
		lin.moveRelativeToPoint(0, 0.127, 0);
		gripper.open();

		///////////////////////////////////////////second cycle///////////////////////////////////////
		ROS_INFO("Action server started, sending goal to eol.");
		// station_dummys::EolGoal goal_eol;
		goal_eol.new_esc_loaded = true;
		int result_eol2 = 0;

		ac_eol.sendGoal(goal_eol, boost::bind(&eolResultCB, _1, _2, &result_eol2),
						boost::bind(&eolActiveCB), boost::bind(&eolFeedbackCB, _1));

		// Ende der Aktionen in der Wartezeit

		//   checking if server finished
		//   if the server finished the result is > 0

		ros::Duration e2(1.0);
		while (ros::ok() && result_eol2 == 0)
		{
			ROS_INFO("EOL Server is not finished yet .... waiting");
			e2.sleep();
		}
		ROS_INFO("EOL Server succeeded with callback! answer is %i: ", result_eol2);

		// Flashstation ausziehen
		ptp.moveToPoint("Flashstation", 2);
		QRTrack(0, 0, -0.1);
		lin.moveRelativeToPoint(0, 0, 0, true, 0, 0, -90);
		lin.moveRelativeToPoint(0.095, 0.033, 0.082);
		gripper.grasp(0.01, 0.10, 20);
		lin.moveRelativeToPoint(0, -0.128, 0);
		gripper.open();
		lin.moveRelativeToPoint(0, 0, -0.05);
		// Bauteil abholen
		lin.moveRelativeToPoint(0, 0, 0, true, 0, 0, 90);
		lin.moveRelativeToPoint(0.068, -0.068, 0);
		lin.moveRelativeToPoint(0, 0, 0.018);
		lin.moveRelativeToPoint(0, 0, 0, true, 0, 29, 0);
		gripper.grasp(0.02, 0.10, 20);
		lin.moveRelativeToPoint(0, 0, -0.05);
		lin.moveRelativeToPoint(0, 0, 0, true, 0, -29, 0);

		// nach qualität des Bauteils dem entsprechenden Ziel liefern
		EolDecision(result_eol);
		// try
		// {
		// 	gripper.close();
		// }
		// catch (const std::exception &e)
		// {
		// 	std::cerr << e.what() << '\n';
		// }
	}

} // namespace rf
