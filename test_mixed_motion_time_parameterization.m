%% TEST_MIXED_MOTION_TIME_PARAMETERIZATION
% Small regression test for forward -> in-place rotate -> forward.
% Run this script from the project root or use run().

rootDir = fileparts(mfilename('fullpath'));
addpath(rootDir);
baseMat = fullfile(rootDir,'data','unicycle_motion_primitives.mat');
testOutputDir = tempname;
mkdir(testOutputDir);
cleanup = onCleanup(@() removeTestOutput(testOutputDir));
[primitives,cfg] = generate_c2_unicycle_motion_primitives(baseMat,testOutputDir,false);

idxForwardH0 = find(strcmp({primitives.action},'forward') & ...
    [primitives.startHeadingBin] == 0,1,'first');
idxRotateLeftH0 = find(strcmp({primitives.action},'rotate_left') & ...
    [primitives.startHeadingBin] == 0,1,'first');
idxForwardH1 = find(strcmp({primitives.action},'forward') & ...
    [primitives.startHeadingBin] == 1,1,'first');

if any(cellfun(@isempty,{idxForwardH0,idxRotateLeftH0,idxForwardH1}))
    error('Could not locate the required base test primitives.');
end

selected = primitives([idxForwardH0 idxRotateLeftH0 idxForwardH1]);
q0 = [0 0 0];
q1 = q0 + double(selected(1).endState);
q2 = [q1(1),q1(2),double(selected(2).endState(3))];
q3 = [q2(1)+double(selected(3).endState(1)), ...
      q2(2)+double(selected(3).endState(2)), ...
      double(selected(3).endState(3))];
pathStates = [q0;q1;q2;q3];

opts = struct('maxLinearSpeed',2.0, ...
    'maxAngularSpeed',1.0, ...
    'maxTangentialAcceleration',0.5, ...
    'maxAngularAcceleration',1.0, ...
    'maxLateralAcceleration',0.5, ...
    'sampleTime',0.01, ...
    'respectPrimitiveSpeedCaps',true);

traj = time_parameterize_unicycle_path(selected,pathStates,opts);
rotationSamples = traj.phaseTypeAtSample == 2;

assert(traj.diagnostics.rotationPrimitiveCount == 1, ...
    'Expected exactly one in-place rotation primitive.');
assert(any(rotationSamples),'The trajectory does not contain a rotation phase.');
assert(max(abs(traj.v(rotationSamples))) < 1e-10, ...
    'Linear velocity should be zero during in-place rotation.');
assert(abs(traj.omega(find(rotationSamples,1,'first'))) < 1e-8, ...
    'Angular velocity should start at zero during rotation.');
assert(abs(traj.omega(find(rotationSamples,1,'last'))) < 1e-8, ...
    'Angular velocity should end at zero during rotation.');
assert(abs(traj.v(1)) < 1e-10 && abs(traj.v(end)) < 1e-10, ...
    'Translation speed should be zero at global start and end.');

fprintf('\nMixed-motion time-parameterization regression test PASSED.\n');
fprintf('  Translation distance: %.4f m\n',traj.pathLength);
fprintf('  Rotation angle:       %.4f deg\n',rad2deg(traj.totalRotationAngle));
fprintf('  Total duration:       %.4f s\n',traj.totalTime);
fprintf('  Rotation samples:     %d\n',nnz(rotationSamples));
fprintf('  Max |v|:              %.4f m/s\n',max(abs(traj.v)));
fprintf('  Max |omega|:          %.4f rad/s\n',max(abs(traj.omega)));
fprintf('  Max |alpha|:          %.4f rad/s^2\n',max(abs(traj.alpha)));

function removeTestOutput(folder)
    if isfolder(folder)
        rmdir(folder,'s');
    end
end
