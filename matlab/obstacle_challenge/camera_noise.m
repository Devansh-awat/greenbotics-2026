function frame = camera_noise(frame, N)
% camera_noise  Degrade a simulated camera frame so it looks less ideal.
%   Called from render_frame.m only when CFG.cam_noise is set, so the
%   default simulator (and every result already in this report) is
%   unchanged.
%
%   N fields (all optional):
%     gain   - lighting variation: each frame's brightness is scaled by a
%              random factor in [1-gain, 1+gain]          (e.g. 0.25)
%     cast   - colour cast: per-frame random offset added to each RGB
%              channel, standard deviation in 0-255 units (e.g. 8)
%     sigma  - sensor noise: per-pixel Gaussian noise, std in 0-255 units
%                                                           (e.g. 12)
%     blur   - box blur kernel size in pixels, 0 or 1 = none (e.g. 3)
%
%   These are generic image degradations, not a calibrated model of our
%   Pi camera: they test whether the HSV detection survives a worse image,
%   not how our specific camera behaves.

if ~isfield(N,'gain'),  N.gain  = 0; end
if ~isfield(N,'cast'),  N.cast  = 0; end
if ~isfield(N,'sigma'), N.sigma = 0; end
if ~isfield(N,'blur'),  N.blur  = 0; end

f = double(frame);

if N.blur > 1
    k = ones(N.blur) / N.blur^2;
    for c = 1:3
        f(:,:,c) = conv2(f(:,:,c), k, 'same');
    end
end

g = 1 + N.gain * (2*rand - 1);
f = f * g;

if N.cast > 0
    cast = N.cast * randn(1,1,3);
    f = f + repmat(cast, size(f,1), size(f,2), 1);
end

if N.sigma > 0
    f = f + N.sigma * randn(size(f));
end

frame = uint8(min(255, max(0, round(f))));
end
