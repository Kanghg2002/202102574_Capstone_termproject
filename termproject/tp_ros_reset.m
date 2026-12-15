function tp_ros_reset()
% TP_ROS_RESET  ROS 2 버스 캐시를 지우고 이 PC 의 MATLAB 이 다시 만들게 한다.
%
%   >> tp_ros_reset
%   >> termproject_setup
%   >> build_tp_avoid
%   그 다음 termproject_oa.slx 를 열고 Ctrl+D (업데이트) -> Run
%
%   언제 쓰는가 — 이런 오류가 날 때
%     "... returns a bus type whose number of fields does not match the number of
%      fields defined in the method 'getOutputDataTypeImpl'."
%
%   왜 생기는가 (추정)
%     +bus_conv_fcns/ 의 변환 함수와 RefCachedMap.mat 은 모델을 업데이트할 때 MATLAB 이
%     만드는 **캐시** 다. 이 폴더의 것은 다른 PC(다른 MATLAB 버전)에서 만들어져 복사됐고,
%     이 PC 가 그 위에 일부만 새로 만들었다. 버스 정의(SL_Bus_*)와 변환 함수가 서로 다른
%     MATLAB 에서 온 채 섞이면 필드 수가 어긋날 수 있다.
%     블록 설정 자체는 정상 동작하는 W09_1_vrx 와 글자까지 같다 (2026-12-12 비교).
%
%   지우는 것 — 전부 다시 만들어지는 생성물이다
%     +bus_conv_fcns/   slprj/   *.slxc   베이스 워크스페이스의 SL_Bus_* 변수
%   모델 파일(.slx)과 스크립트는 건드리지 않는다.

    here = fileparts(mfilename('fullpath'));
    cd(here);

    %  열려 있는 모델 중 이 폴더의 것을 닫는다. 고친 채 저장하지 않은 모델이 있으면 멈춘다
    open_mdl = find_system('type', 'block_diagram');
    for k = 1:numel(open_mdl)
        mdl = open_mdl{k};
        f = get_param(mdl, 'FileName');
        if isempty(f) || ~startsWith(f, here), continue; end
        if strcmp(get_param(mdl, 'Dirty'), 'on')
            error('tp_ros_reset:dirty', ...
                  '%s 에 저장하지 않은 변경이 있다. 저장하거나 닫은 뒤 다시 실행하십시오.', mdl);
        end
        close_system(mdl, 0);
        fprintf('  닫음: %s\n', mdl);
    end

    if isfolder(fullfile(here, '+bus_conv_fcns'))
        rmdir(fullfile(here, '+bus_conv_fcns'), 's');
        fprintf('  지움: +bus_conv_fcns/\n');
    end
    if isfolder(fullfile(here, 'slprj'))
        rmdir(fullfile(here, 'slprj'), 's');
        fprintf('  지움: slprj/\n');
    end
    c = dir(fullfile(here, '*.slxc'));
    for k = 1:numel(c)
        delete(fullfile(here, c(k).name));
        fprintf('  지움: %s\n', c(k).name);
    end

    evalin('base', 'clear SL_Bus_*');
    clear functions; %#ok<CLFUNC>
    rehash;
    fprintf(['완료. 다음 순서로 다시 실행하십시오:\n' ...
             '  termproject_setup -> build_tp_avoid -> termproject_oa.slx 열기 -> Ctrl+D -> Run\n']);
end
