function [summary,paired] = summarize_bias(folder)
% Check Simulink reference and compute paired differences / 保存済みのSimulink値と照合して対応差を集計
if nargin<1,folder=fullfile(fileparts(mfilename('fullpath')),'results','bias');end
names=["factors","fixed","discrete","sensor","validation","decimal","heading"];
counts=[11 4 4 4 3 1 1];
metrics=["Horizontal_m","Height_m","Velocity3D_mps","Roll_deg","Pitch_deg","Heading_deg", ...
    "NIS","GyroBias3D_radps","CorrectionRMS_deg","PropagationRMS_deg","ZBiasRMSE_radps","MaxCorrection_deg"];
summary=table; test=table;
for j=1:numel(names)
    data=readtable(fullfile(folder,names(j)+".csv"),'TextType','string');
    expected=(2007:2009)';
    if j>4
        expected=(3001:3012)';
        if isempty(test),test=data;else,test=[test;data];end %#ok<AGROW>
    end
    labels=unique(data.Case,'stable');
    assert(numel(labels)==counts(j),'Incomplete set of conditions.');
    for label=labels'
        d=sortrows(data(data.Case==label,:),'Seed');
        assert(isequal(d.Seed,expected),'Incomplete set of seeds.');
        a=array2table(mean(d{:,metrics},1),'VariableNames',metrics);
        a=addvars(a,names(j),label,height(d),'Before',1,'NewVariableNames',{'Group','Case','NumSeeds'});
        if isempty(summary),summary=a;else,summary=[summary;a];end %#ok<AGROW>
    end
    if j==1
        old=readtable(fullfile(folder,'..','comparison','runs.csv'),'TextType','string');
        origin=["M2_drift","M2_sec432","M2_matched"];
        for i=1:3
            d=sortrows(data(data.Case==labels(i),:),'Seed');
            ref=sortrows(old(old.Case==origin(i) & ismember(old.Seed,expected),:),'Seed');
            assert(isequal(ref.Seed,expected),'Reference comparison requires seeds 2007:2009.');
            err=max(abs(d{:,metrics(1:8)}-ref{:,metrics(1:8)}),[],'all');
            assert(err<1e-7,'Simulink replay mismatch.');
            fprintf('Simulink check %s max difference %.3g\n',labels(i),err);
        end
    end
end
% Two-sided 95% paired t interval for 12 independent seeds (df=11), no multiple testing correction.
% 12系列の探索的な対応差。差 = 変更後 - 基準。負ならRMSEが低下。多重比較補正なし。
comparisons=["off" "matched";"matched" "matchedZeroP";"matched" "decimal";"matched" "heading2deg"];
paired=table;
for k=1:size(comparisons,1)
    a=sortrows(test(test.Case==comparisons(k,1),:),'Seed');
    b=sortrows(test(test.Case==comparisons(k,2),:),'Seed');
    assert(isequal(a.Seed,b.Seed) && height(a)==12);
    for name=metrics([1:6 8 11])
        u=a.(name);v=b.(name); change=v-u;
        margin=2.2009851601*std(change)/sqrt(12);
        row=table(comparisons(k,1),comparisons(k,2),name,mean(u),mean(v),sum(change<0), ...
            100*(1-mean(v)/mean(u)),mean(change),mean(change)-margin,mean(change)+margin, ...
            'VariableNames',{'Reference','Candidate','Metric','MeanReference','MeanCandidate', ...
            'WinsOf12','ReductionPercent','MeanChange','Lower95','Upper95'});
        if isempty(paired),paired=row;else,paired=[paired;row];end %#ok<AGROW>
    end
end
writetable(summary,fullfile(folder,'means.csv'));
writetable(paired,fullfile(folder,'paired.csv'));
disp(paired(paired.Candidate=="matched",:))
end
