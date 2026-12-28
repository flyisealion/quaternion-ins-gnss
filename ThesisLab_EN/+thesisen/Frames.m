classdef Frames
    % Scalar-first Hamilton quaternions. C maps child axes to parent axes.
    methods (Static)
        function r = mul(p, q)
            scalar = p(1) * q(1) - p(2:4)' * q(2:4);
            vector = p(1) * q(2:4) + q(1) * p(2:4) + cross(p(2:4), q(2:4));
            r = [scalar; vector];
        end

        function q = rot(v)
            angle = norm(v);
            if angle < 1e-7
                scale = 0.5 - angle * angle / 48;
            else
                scale = sin(angle / 2) / angle;
            end
            q = [cos(angle / 2); scale * v];
        end

        function C = matrix(q)
            s = q(1);
            x = q(2);
            y = q(3);
            z = q(4);

            C = [
                1 - 2*(y*y + z*z),     2*(x*y - s*z),     2*(x*z + s*y)
                    2*(x*y + s*z), 1 - 2*(x*x + z*z),     2*(y*z - s*x)
                    2*(x*z - s*y),     2*(y*z + s*x), 1 - 2*(x*x + y*y)
            ];
        end

        function A = skew(v)
            % A * u is the cross product of v and u.
            A = [
                    0, -v(3),  v(2)
                 v(3),     0, -v(1)
                -v(2),  v(1),     0
            ];
        end

        function q = location(lat, lon)
            % (B.10.1). Initial wander azimuth is zero.
            longitudeRotation = thesisen.Frames.rot([0; 0; lon]);
            latitudeRotation  = thesisen.Frames.rot([0; -pi/2 - lat; 0]);
            q = thesisen.Frames.mul(longitudeRotation, latitudeRotation);
        end

        function [M, N, g] = earth(sinLat, h)
            % WGS-84 curvature radii in meters. Inputs can be arrays.
            a = 6378137;
            e2 = 0.0818191908426^2;
            t = 1 - e2 * sinLat.^2;

            N = a ./ sqrt(t);
            M = N .* (1 - e2) ./ t;

            % Normal gravity already includes centrifugal acceleration.
            latitudeFactor = 1 + 0.00193185138639 * sinLat.^2;
            surfaceGravity = 9.7803267714 * latitudeFactor ./ sqrt(t);
            g = surfaceGravity .* (a ./ (a + h)).^2;
        end

        function [S, wi, W, g] = rates(z, h)
            % Row 3 of C_en gives the Earth spin axis in wander coordinates.
            cosLat = max(hypot(z(1), z(2)), 1e-12);
            ca =  z(1) / cosLat;
            sa = -z(2) / cosLat;
            S = [
                ca, -sa, 0
                sa,  ca, 0
                 0,   0, 1
            ];

            % S maps wander velocity to NED. W maps velocity to transport rate.
            [M, N, g] = thesisen.Frames.earth(-z(3), h);
            wi = 7.292115e-5 * z(:);
            rateNED = [
                           0, 1 / (N + h), 0
                -1 / (M + h),           0, 0
                           0,           0, 0
            ];
            W = S' * rateNED * S;
        end

        function y = output(x)
            E = thesisen.Frames.matrix(x(4:7));
            [S, ~, ~, ~] = thesisen.Frames.rates(E(3,:), x(8));
            bodyToNED = S * thesisen.Frames.matrix(x(9:12));

            up = -E(:,3);
            lat = atan2(up(3), hypot(up(1), up(2)));
            lon = atan2(up(2), up(1));

            horizontal = hypot(bodyToNED(1,1), bodyToNED(2,1));
            roll    = atan2(bodyToNED(3,2), bodyToNED(3,3));
            pitch   = atan2(-bodyToNED(3,1), horizontal);
            heading = atan2(bodyToNED(2,1), bodyToNED(1,1));

            % Preserve the 17 output channels used by scopes and evaluateRun.
            y = [
                lat
                lon
                x(8)
                S * x(1:3)
                roll
                pitch
                heading
                x(13:15)
                norm(x(4:7))
                norm(x(9:12))
                x(16:18)
            ];
        end
    end
end
