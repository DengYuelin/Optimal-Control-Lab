classdef TestRaceSpeed < matlab.unittest.TestCase
    % Check speed propagation independently of the two-pass implementation.
    methods (TestClassSetup)
        function courseRoot(t)
            t.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))))
        end
    end
    methods (Test)
        function openStop(t)
            ds = [.1;.4;.25;.05];
            limits = [0;5;5;5;0];
            a = lab.racing.speed_envelope(ds,zeros(5,1),.75,limits,.76,false);
            s = [0;cumsum(ds)];
            t.verifyEqual(a.v.^2,min(2*a.drive*s,2*a.brake*(s(end)-s)),'AbsTol',1e-12)
            t.verifyEqual(a.v([1 end]),[0;0])
            t.verifyGreaterThan(a.forward(end-1),a.v(end-1))
        end

        function cyclicDistances(t)
            ds = [.13;.26;.08;.2;.17;.25];
            kappa = [.1;-.8;.01;.2;.7;-.4];
            cap = [4;3;1.2;4;3;3];
            a = lab.racing.speed_envelope(ds,kappa,.44,cap,.76,true);
            s = [0;cumsum(ds(1:end-1))];
            % Every point j limits the speed at i via two possible walks.
            fwd = mod(s-s',sum(ds));
            rev = mod(s'-s,sum(ds));
            expected = min(a.point'.^2+2*min(a.drive*fwd,a.brake*rev),[],2);
            t.verifyEqual(a.v.^2,expected,'AbsTol',1e-12)
            rotated = lab.racing.speed_envelope(circshift(ds,2),circshift(kappa,2),.44,circshift(cap,2));
            t.verifyEqual(rotated.v,circshift(a.v,2),'AbsTol',1e-12)
        end

        function noLongitudinalReserve(t)
            a = lab.racing.speed_envelope(ones(6,1),[0;1;0;0;0;0],.75,4,1);
            t.verifyEqual([a.drive a.brake],[0 0])
            t.verifyEqual(a.v,repmat(min(a.point),6,1))
        end

        function badSeam(t)
            t.verifyError(@() lab.racing.speed_envelope(ones(3,1),zeros(4,1),.75),'lab:SpeedSize')
            t.verifyError(@() lab.racing.speed_envelope(ones(4,1),zeros(4,1),.75,[3;2]),'lab:SpeedSize')
        end

        function learnedLap(t)
            r = chapter3_17(false);
            t.verifyEqual(r.seamError,0,'AbsTol',1e-10)
            t.verifyGreaterThan(r.summary.brakeOver(2),0)
            t.verifyEqual(find(r.ax(:,3)<-r.normal.brake-1e-9),r.focus)
            t.verifyEqual(r.summary{[4 6],7:9},zeros(2,3))
            t.verifyGreaterThan(r.summary.peakRatio(5),1)
            t.verifyLessThan(r.summary.peakRatio([4 6]),1)
            t.verifyEqual(r.braking.entry,r.v(r.focus,[4 6])','AbsTol',1e-10)
            t.verifyLessThan(r.braking.startM(2),r.braking.startM(1))
            t.verifyLessThanOrEqual(r.low.v,r.normal.v+1e-10)
        end
    end
end
