function G = antenna_gain(angle_deg, params)
% Simple directional antenna gain model as function of angle off-boresight (deg)
% angle_deg can be scalar or vector. Boresight is 0 deg.
% We'll model main lobe as cos^n shape normalized to params.maxGain.
bw = params.beamwidth_deg; % e.g., 60 deg
% define roll-off exponent from beamwidth
n = max(1, 10*(60/bw)); % bigger n => narrower mainlobe
G = params.minGain + (params.maxGain - params.minGain) * (cosd(min(angle_deg,90)).^n);
% outside 90 deg set to minGain
G(angle_deg>90) = params.minGain;
end
