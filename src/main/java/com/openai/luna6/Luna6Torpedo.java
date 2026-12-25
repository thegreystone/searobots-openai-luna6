package com.openai.luna6;

import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoInput;
import se.hirt.searobots.api.TorpedoLaunchContext;
import se.hirt.searobots.api.TorpedoOutput;
import se.hirt.searobots.api.Vec3;

import java.util.List;

/** A lead-guided search torpedo that switches to measured active-sonar homing. */
public final class Luna6Torpedo implements TorpedoController {
	private static final double TORPEDO_SPEED_ESTIMATE = 21.5;
	private static final double FLOOR_CLEARANCE = 42.0;
	private static final double MIN_DEPTH = -16.0;
	private static final double PING_RANGE = 3_400.0;
	private static final double OWN_SHIP_FILTER_RADIUS = 520.0;
	private static final double MANUAL_DETONATE_RANGE = 32.0;

	private TerrainMap terrain;
	private double targetX;
	private double targetY;
	private double targetZ = -190.0;
	private double targetHeading;
	private double targetSpeed;
	private double targetTurnRate;
	private double parentX;
	private double parentY;
	private double parentVelocityX;
	private double parentVelocityY;
	private double laneOffset;
	private boolean hasTarget;
	private long lastMeasurementTick;
	private long firstTick;
	private boolean tickInitialized;

	@Override
	public void onLaunch(TorpedoLaunchContext context) {
		terrain = context.terrain();
		Vec3 launch = context.launchPosition();
		parentX = launch.x();
		parentY = launch.y();
		targetTurnRate = 0.0;
		tickInitialized = false;
		String data = context.missionData();
		if (data == null || data.isBlank()) return;
		String[] parts = data.split(",");
		try {
			if (parts.length >= 3) {
				targetX = Double.parseDouble(parts[0]);
				targetY = Double.parseDouble(parts[1]);
				targetZ = Double.parseDouble(parts[2]);
				hasTarget = Double.isFinite(targetX) && Double.isFinite(targetY) && Double.isFinite(targetZ);
			}
			if (parts.length >= 5) {
				targetHeading = Double.parseDouble(parts[3]);
				targetSpeed = Math.clamp(Double.parseDouble(parts[4]), 0.0, 18.0);
			}
			if (parts.length >= 7) {
				parentX = Double.parseDouble(parts[5]);
				parentY = Double.parseDouble(parts[6]);
			}
			if (parts.length >= 9) {
				parentVelocityX = Double.parseDouble(parts[7]);
				parentVelocityY = Double.parseDouble(parts[8]);
			}
			if (parts.length >= 10) laneOffset = Math.clamp(Double.parseDouble(parts[9]), -40.0, 40.0);
		} catch (NumberFormatException ignored) {
			hasTarget = false;
		}
	}

	@Override
	public void onTick(TorpedoInput input, TorpedoOutput output) {
		Pose pose = input.self();
		Vec3 position = pose.position();
		output.setThrottle(1.0);

		if (!tickInitialized) {
			firstTick = input.tick();
			lastMeasurementTick = input.tick();
			tickInitialized = true;
		}
		double elapsed = (input.tick() - firstTick) * input.deltaTimeSeconds();
		double expectedAge = Math.max(0.0, (input.tick() - lastMeasurementTick) * input.deltaTimeSeconds());
		double expectedX = hasTarget ? targetX + Math.sin(targetHeading) * targetSpeed * expectedAge : Double.NaN;
		double expectedY = hasTarget ? targetY + Math.cos(targetHeading) * targetSpeed * expectedAge : Double.NaN;
		SonarContact measured = bestMeasuredTarget(input.activeSonarReturns(), position, input.tick(), elapsed, expectedX, expectedY);
		if (measured != null) {
			targetX = position.x() + Math.sin(measured.bearing()) * measured.range();
			targetY = position.y() + Math.cos(measured.bearing()) * measured.range();
			if (Double.isFinite(measured.estimatedDepth())) targetZ = measured.estimatedDepth();
			if (Double.isFinite(measured.estimatedHeading())) {
				double measuredHeading = measured.estimatedHeading();
				if (hasTarget) {
					double elapsedSinceFix = Math.max(input.deltaTimeSeconds(),
						(input.tick() - lastMeasurementTick) * input.deltaTimeSeconds());
					if (elapsedSinceFix >= 1.0) {
						double observedTurnRate = shortestDelta(targetHeading, measuredHeading) / elapsedSinceFix;
						targetTurnRate = Math.clamp(targetTurnRate * 0.7 + observedTurnRate * 0.3,
							-Math.toRadians(0.75), Math.toRadians(0.75));
					}
				}
				targetHeading = measuredHeading;
			}
			if (Double.isFinite(measured.estimatedSpeed())) targetSpeed = Math.clamp(measured.estimatedSpeed(), 0.0, 18.0);
			hasTarget = true;
			lastMeasurementTick = input.tick();
		}

		double range = hasTarget ? Math.hypot(targetX - position.x(), targetY - position.y()) : Double.POSITIVE_INFINITY;
		if (input.activeSonarCooldownTicks() == 0 && (range < PING_RANGE || !hasTarget)) output.activeSonarPing();
		if (!hasTarget) {
			output.setRudder(0.0);
			output.setSternPlanes(0.0);
			return;
		}

		double sinceMeasurement = Math.max(0.0, (input.tick() - lastMeasurementTick) * input.deltaTimeSeconds());
		double currentTargetX = predictedTargetX(sinceMeasurement);
		double currentTargetY = predictedTargetY(sinceMeasurement);
		double leadTime = Math.clamp(Math.hypot(currentTargetX - position.x(), currentTargetY - position.y())
				/ TORPEDO_SPEED_ESTIMATE, 0.0, 45.0);
		double tx = predictedTargetX(sinceMeasurement + leadTime);
		double ty = predictedTargetY(sinceMeasurement + leadTime);
		double aimRange = Math.max(1.0, Math.hypot(tx - position.x(), ty - position.y()));
		double laneX = -(ty - position.y()) / aimRange * laneOffset;
		double laneY = (tx - position.x()) / aimRange * laneOffset;
		tx += laneX;
		ty += laneY;
		double desiredHeading = Math.atan2(tx - position.x(), ty - position.y());
		double safeDepth = safeTargetDepth(position, desiredHeading, targetZ);
		double desiredPitch = Math.clamp(Math.atan2(safeDepth - position.z(), Math.max(120.0, Math.hypot(tx - position.x(), ty - position.y()))),
				-Math.toRadians(22.0), Math.toRadians(22.0));
		double headingError = shortestDelta(pose.heading(), desiredHeading);
		double pitchError = desiredPitch - pose.pitch();
		output.setRudder(Math.clamp(headingError / Math.toRadians(25.0), -1.0, 1.0));
		output.setSternPlanes(Math.clamp(pitchError / Math.toRadians(12.0), -1.0, 1.0));
		output.publishTarget(tx, ty, safeDepth);
		if (Math.hypot(currentTargetX - position.x(), currentTargetY - position.y()) < MANUAL_DETONATE_RANGE
				&& Math.abs(targetZ - position.z()) < 50.0) output.detonate();
	}

	private double predictedTargetX(double seconds) {
		if (Math.abs(targetTurnRate) < 1.0e-4) return targetX + Math.sin(targetHeading) * targetSpeed * seconds;
		double futureHeading = targetHeading + targetTurnRate * seconds;
		return targetX + targetSpeed / targetTurnRate * (Math.cos(targetHeading) - Math.cos(futureHeading));
	}

	private double predictedTargetY(double seconds) {
		if (Math.abs(targetTurnRate) < 1.0e-4) return targetY + Math.cos(targetHeading) * targetSpeed * seconds;
		double futureHeading = targetHeading + targetTurnRate * seconds;
		return targetY + targetSpeed / targetTurnRate * (Math.sin(futureHeading) - Math.sin(targetHeading));
	}

	private SonarContact bestMeasuredTarget(List<SonarContact> contacts, Vec3 position, long tick,
			double elapsed, double expectedX, double expectedY) {
		SonarContact best = null;
		double bestScore = Double.NEGATIVE_INFINITY;
		for (SonarContact contact : contacts) {
			if (contact.classification() == SonarContact.Classification.TORPEDO
					|| !(contact.range() > 0.0) || !Double.isFinite(contact.bearing())) continue;
			double x = position.x() + Math.sin(contact.bearing()) * contact.range();
			double y = position.y() + Math.cos(contact.bearing()) * contact.range();
			double parentExpectedX = parentX + parentVelocityX * elapsed;
			double parentExpectedY = parentY + parentVelocityY * elapsed;
			double parentDistance = Math.hypot(x - parentExpectedX, y - parentExpectedY);
			double targetDistance = hasTarget ? Math.hypot(x - expectedX, y - expectedY) : 0.0;
			double ownShipRadius = OWN_SHIP_FILTER_RADIUS + Math.min(900.0, elapsed * 2.5);
			if (parentDistance < ownShipRadius && (!hasTarget || targetDistance > 650.0)) continue;
			if (hasTarget && targetDistance > Math.max(2_200.0, Math.hypot(expectedX - position.x(), expectedY - position.y()) * 0.75)) continue;
			double score = (contact.classification() == SonarContact.Classification.SUBMARINE ? 5.0 : 0.0)
					+ Math.clamp(finiteOr(contact.solutionQuality(), 0.0), 0.0, 1.0) * 2.0
					+ Math.clamp(finiteOr(contact.signalExcess(), 0.0), -40.0, 40.0) * 0.02
					- targetDistance * 0.001
					- contact.range() * 0.00003;
			if (score > bestScore) {
				bestScore = score;
				best = contact;
			}
		}
		return best;
	}

	private static double finiteOr(double value, double fallback) {
		return Double.isFinite(value) ? value : fallback;
	}

	private double safeTargetDepth(Vec3 position, double heading, double desired) {
		double floor = terrain.elevationAt(position.x(), position.y());
		for (int distance : new int[] {100, 250, 500}) {
			floor = Math.max(floor, terrain.elevationAt(position.x() + Math.sin(heading) * distance,
					position.y() + Math.cos(heading) * distance));
		}
		return Math.min(MIN_DEPTH, Math.max(desired, floor + FLOOR_CLEARANCE));
	}

	private static double shortestDelta(double from, double to) {
		double diff = (to - from) % (Math.PI * 2.0);
		if (diff > Math.PI) diff -= Math.PI * 2.0;
		if (diff < -Math.PI) diff += Math.PI * 2.0;
		return diff;
	}
}
