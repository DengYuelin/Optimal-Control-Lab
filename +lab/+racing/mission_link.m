function io = mission_link(source)
    % MISSION_LINK   Exchange one action and four INI samples or verify an onboard tape.
    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    folder = fullfile(root,'results','mission');
    live = source=="live";
    if ismember(source,["bundled","sparse"]), folder = fullfile(root,'data','RCA2','mission'); end
    file = fullfile(folder,'drive.csv');
    laser = fullfile(folder,'ranges.csv');
    if live
        token = strtrim(fileread(fullfile(folder,'ready.txt')));
        assert(~isempty(regexp(token,'^[a-z0-9]+$','once')),'lab:Mission','Invalid session.')
        request = fullfile(folder,[token '-in.csv']);
        response = fullfile(folder,[token '-out.csv']);
        tape = zeros(30001,13);
        ranges = zeros(7501,417);
    else
        tape = readmatrix(file);
        ranges = readmatrix(laser);
        width = 417;
        if source=="sparse"
            % The two INI runs agree exactly through the last shared step.
            % Store only the tail from the 216-beam run after they diverge.
            tail = readmatrix(fullfile(folder,'sparse-drive.csv'));
            beams = readmatrix(fullfile(folder,'sparse-ranges.csv'));
            width = 217;
            tape = [tape(tape(:,1)<tail(1,1),:);tail];
            ranges = [ranges(ranges(:,1)<beams(1,1),1:width);beams];
        end
        assert(size(tape,2)==13 && size(ranges,2)==width && ...
            size(tape,1)==4*size(ranges,1)-3 && all(isfinite(tape),'all') && ...
            all(isfinite(ranges),'all') && all(tape(:,1)==(0:size(tape,1)-1)') && ...
            all(ranges(:,1)==tape(1:4:end,1)) && all(ranges(:,2:end)>0,'all'),...
            'lab:MissionTape','Invalid sensor tape or physics clock.')
    end
    count = 0;
    err = 0;
    io.tick = @tick;
    io.finish = @finish;

    function [sensors,truth,rho] = tick(msg)
        count = count+1;
        ii = max(1,4*count-6):4*count-3;
        n = numel(ii);
        if live
            d = exchange(msg);
            assert(numel(d)==9*n+416,'lab:Mission','Unexpected number of INI samples or rays.')
            sensors = reshape(d(1:4*n),4,n)';
            truth = reshape(d(4*n+1:9*n),5,n)';
            rho = d(9*n+1:end);
            tape(ii,:) = [ii'-1 repmat(msg,n,1) sensors truth];
            ranges(count,:) = [ii(end)-1 round(rho*1000)];
        else
            assert(ii(end)<=size(tape,1),'lab:MissionTape','Replay ran past last sample.')
            err = max(err,max(abs(tape(ii,2:4)-msg),[],'all'));
            assert(err<1e-6,'lab:MissionReplay','Control mismatch at tick %d.',count-1)
            sensors = tape(ii,5:8);
            truth = tape(ii,9:13);
            rho = ranges(count,2:end)/1000;
        end
    end

    function maxError = finish()
        if live
            count = count+1;
            exchange(2);
            saveTable(file,'step,race,steer,acc,omegaRear,gyroZ,ax,ay,xR,yR,psi,vx,contact',...
                tape(1:4*(count-2)+1,:),'%.17g');
            saveTable(laser,'',ranges(1:count-1,:),'%d');
            maxError = NaN;
        else
            assert(count==size(ranges,1),'lab:MissionTape','Unexpected data after termination.')
            maxError = err;
        end
    end

    function data = exchange(msg)
        fid = fopen(request,'w');
        assert(fid>=0,'lab:Mission','Cannot write a request.')
        fprintf(fid,'%.17g ',[count msg]);
        fprintf(fid,'\n');
        fclose(fid);
        timer = tic;
        while toc(timer)<45
            fid = fopen(response,'r');
            if fid>=0
                values = fscanf(fid,'%f')';
                fclose(fid);
                if ~isempty(values) && values(1)==count
                    data = values(2:end);
                    assert(~isequal(data,-999) && all(isfinite(data)),...
                        'lab:Mission','Plant failure. Check WSL output.')
                    return
                end
            end
            pause(.001)
        end
        error('lab:Mission','No response. Start bash racing/explore/run.sh mission first.')
    end
end

function saveTable(file,header,a,format)
    fid = fopen(file,'w');
    assert(fid>=0,'lab:MissionTape','Cannot write the closed-loop log.')
    cleanup = onCleanup(@() fclose(fid));
    if ~isempty(header), fprintf(fid,'%s\n',header); end
    fprintf(fid,[format repmat([',' format],1,size(a,2)-1) '\n'],a');
end
