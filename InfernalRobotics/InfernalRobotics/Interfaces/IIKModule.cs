using UnityEngine;

﻿namespace InfernalRobotics_v3.Interfaces
{
	public interface IIKModule
	{
		void Reset();
		
		bool SelectActiveGroup(Interfaces.IServoGroup g);

		void SetLimiter(Interfaces.IServoGroup g, bool active);
		bool GetLimiter(Interfaces.IServoGroup g);

		void SetDirectMode(Interfaces.IServoGroup g, bool active);
		bool GetDirectMode(Interfaces.IServoGroup g);

		void Relax(Interfaces.IServoGroup g, int factor);

		void SelectEndEffector(Interfaces.IServoGroup g);

		void SetShowPosition(Interfaces.IServoGroup g, bool show);
		bool GetShowPosition(Interfaces.IServoGroup g);

		void Action1(Interfaces.IServoGroup g);
		void Action2(Interfaces.IServoGroup g);

		void SetTargetPosition(Interfaces.IServoGroup g, Vector3 worldPosition);
		void SetTargetRotation(Interfaces.IServoGroup g, Quaternion worldRotation);
		void SetTargetTransform(Interfaces.IServoGroup g, Transform worldTarget);
		Vector3 GetTargetPosition(Interfaces.IServoGroup g);
		Quaternion GetTargetRotation(Interfaces.IServoGroup g);
		void Solve(Interfaces.IServoGroup g);
	}
}
