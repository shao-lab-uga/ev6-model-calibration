function audit_EV6_simulink_parameters(modelPath, outputCsv)
%AUDIT_EV6_SIMULINK_PARAMETERS Offline, read-only SLX parameter inventory.
% MATLAB/Simulink R2024a compatible; does NOT load or compile the model.
%
% Why offline? The EV6 model references missing dSPACE system targets,
% libraries, System objects, a data dictionary, and a PreLoadFcn MAT-file.
% These dependencies can make load_system/find_system unreliable.
% Simulink .slx files are ZIP archives containing XML descriptions. This
% tool scans those descriptions directly without executing callbacks.
%
% Usage:
%   audit_EV6_simulink_parameters
%   audit_EV6_simulink_parameters('C:\path\to\EV6_final.slx')
%   audit_EV6_simulink_parameters('C:\path\to\EV6_final.slx', ...
%       'C:\path\to\EV6_Offline_Parameter_Audit.csv')
%
% Output columns include source XML, block name/SID/type, parameter name,
% raw parameter expression, and why it was selected.
%
% IMPORTANT LIMITATIONS:
% - These are candidate stored values, NOT validated active-variant values.
% - Masked, linked, inherited and data-dictionary values may be unresolved.
% - A raw value such as 'Cd' needs a separate workspace/dictionary lookup.
% - Never use this CSV alone to claim a physical parameter was verified.

    if nargin < 1 || isempty(modelPath)
        [f,p] = uigetfile('*.slx', 'Select the EV6 Simulink SLX file');
        if isequal(f,0)
            fprintf('Audit cancelled.\n');
            return;
        end
        modelPath = fullfile(p,f);
    end
    modelPath = char(modelPath);
    if ~isfile(modelPath)
        error('SLX file not found: %s', modelPath);
    end
    if nargin < 2 || isempty(outputCsv)
        [folder,base] = fileparts(modelPath);
        outputCsv = fullfile(folder,[base '_Offline_Parameter_Audit.csv']);
    end
    outputCsv = char(outputCsv);

    % Never run model callbacks or resolve compiled variants. Read .slx as ZIP.
    tempDir = tempname;
    mkdir(tempDir);
    cleanupObj = onCleanup(@() cleanTemporaryDirectory(tempDir)); %#ok<NASGU>
    try
        unzip(modelPath,tempDir);
    catch ME
        error('Unable to unpack SLX archive: %s', ME.message);
    end

    xmlFiles = dir(fullfile(tempDir,'**','*.xml'));
    if isempty(xmlFiles)
        xmlFiles = dir(fullfile(tempDir,'*.xml'));
    end
    if isempty(xmlFiles)
        error('The selected SLX did not contain readable XML files.');
    end

    % Broad search provides DISCOVERY rather than a prematurely narrowed list.
    physical = ['mass|inertia|aero|aerodynamic|drag|frontal|air.?density|' ...
        'road.?load|rolling|resistan|radius|tire|tyre|wheel|gear|' ...
        'differential|drivetrain|final.?drive|axle|weight|wind|' ...
        'torque|powertrain|vehicle.?body|chassis|vehicle.?dynamics|' ...
        'c_rr|c_d|\<cd\>|\<crr\>'];
    plantContext = ['vehicle|chassis|body|wheel|tire|tyre|aero|drag|' ...
        'plant|axle|drivetrain|powertrain|road|rolling|suspension|motor'];
    genericParameter = ['^(value|gain|constant|initialcondition|initialvalue|' ...
        'parameter|parameters|coefficient|coefficients|expression|' ...
        'numberofwheels|numwheels|radius|mass)$'];

    % SourceXML, BlockName, SID, BlockType, Parameter, RawValue, MatchReason
    rows = cell(0,7);
    totalBlocks = 0;
    readableFiles = 0;
    parseFailures = 0;

    for fi = 1:numel(xmlFiles)
        f = fullfile(xmlFiles(fi).folder,xmlFiles(fi).name);
        source = strrep(f,[tempDir filesep],'');
        try
            doc = xmlread(f);
        catch ME
            parseFailures = parseFailures + 1;
            fprintf('Skipping XML %s: %s\n',source,ME.message);
            continue;
        end
        readableFiles = readableFiles + 1;

        % Most blocks live in simulink/systems/system_*.xml, not in
        % simulink/blockdiagram.xml. Scan ALL XML entries to avoid 0 blocks.
        blocks = doc.getElementsByTagName('Block');
        totalBlocks = totalBlocks + blocks.getLength();

        for bi = 0:blocks.getLength()-1
            block = blocks.item(bi);
            name = nodeAttr(block,'Name');
            sid = nodeAttr(block,'SID');
            blockType = nodeAttr(block,'BlockType');
            blockLabel = sprintf('%s [SID:%s]',name,sid);

            pnodes = block.getElementsByTagName('P');
            for pi = 0:pnodes.getLength()-1
                p = pnodes.item(pi);
                % Do not attribute parameters from nested blocks to parent.
                if ~sameJavaNode(nearestBlock(p),block)
                    continue;
                end
                pName = nodeAttr(p,'Name');
                maskName = nearestMaskParameterName(p,block);
                if ~isempty(maskName)
                    pName = [maskName '.' pName];
                end
                raw = trimText(char(p.getTextContent()));
                if isempty(raw)
                    continue;
                end
                why = '';
                if hasTerm(pName,physical)
                    why = 'parameter-name';
                elseif hasTerm(name,physical) && ...
                        (hasTerm(pName,genericParameter) || numel(raw)<180)
                    why = 'block-name';
                elseif hasTerm(name,plantContext) && hasTerm(pName,genericParameter)
                    why = 'plant-context';
                elseif numel(raw)<=200 && hasTerm(raw,physical)
                    why = 'expression';
                end
                if ~isempty(why)
                    rows(end+1,:) = {source,blockLabel,sid,blockType, ...
                        pName,limitText(raw,600),why}; %#ok<AGROW>
                end
            end
        end

        % Model-level metadata and variable declarations outside blocks.
        pnodes = doc.getElementsByTagName('P');
        for pi = 0:pnodes.getLength()-1
            p = pnodes.item(pi);
            if ~isempty(nearestBlock(p))
                continue;
            end
            pName = nodeAttr(p,'Name');
            raw = trimText(char(p.getTextContent()));
            if isempty(raw), continue; end
            if hasTerm(pName,physical) || ...
                    (numel(raw)<=160 && hasTerm(raw,physical)) || ...
                    strcmpi(pName,'DataDictionary')
                context = char(p.getParentNode().getNodeName());
                rows(end+1,:) = {source,['[model-level ' context ']'], ...
                    '', '', pName,limitText(raw,600),'model-metadata'}; %#ok<AGROW>
            end
        end

        % Some mask/default expressions are stored as Parameter elements
        % with attributes (and not just P elements). Include those too.
        params = doc.getElementsByTagName('Parameter');
        for pi = 0:params.getLength()-1
            p = params.item(pi);
            n = nodeAttr(p,'Name');
            if isempty(n) || ~hasTerm(n,physical)
                continue;
            end
            b = nearestBlock(p);
            if isempty(b)
                bn = '[parameter outside block]'; sid = ''; bt = '';
            else
                bn = nodeAttr(b,'Name');
                sid = nodeAttr(b,'SID');
                bt = nodeAttr(b,'BlockType');
            end
            raw = nodeAttr(p,'Value');
            if isempty(raw), raw = trimText(char(p.getTextContent())); end
            rows(end+1,:) = {source,bn,sid,bt, n, ...
                limitText(raw,600),'mask-parameter'}; %#ok<AGROW>
        end
    end

    if isempty(rows)
        rows = cell(0,7); % Produce a valid header-only CSV.
    end
    T = cell2table(rows,'VariableNames', ...
        {'SourceXML','BlockName','BlockSID','BlockType', ...
         'Parameter','RawValue','MatchReason'});
    T = unique(T,'rows','stable');
    writetable(T,outputCsv);

    fprintf('\nEV6 OFFLINE PARAMETER AUDIT COMPLETE\n');
    fprintf('Selected SLX:  %s\n',modelPath);
    fprintf('XML readable:  %d of %d (%d failures)\n', ...
        readableFiles,numel(xmlFiles),parseFailures);
    fprintf('Stored blocks: %d (no callback execution)\n',totalBlocks);
    fprintf('Candidates:    %d\n',height(T));
    fprintf('CSV saved:     %s\n',outputCsv);
    fprintf(['These are stored parameter EXPRESSIONS and model metadata; ' ...
        'linked dictionaries, inactive variants, and external libraries ' ...
        'still require independent verification.\n']);

    if totalBlocks == 0
        warning(['No Block elements found inside this archive. ' ...
            'Please confirm that this is the final, nonempty SLX file.']);
    elseif height(T) == 0
        warning('Blocks were read, but no parameter candidates matched.');
    end
end

function name = nodeAttr(n,key)
    name = '';
    try
        if n.hasAttributes()
            val = n.getAttributes().getNamedItem(key);
            if ~isempty(val), name = char(val.getNodeValue()); end
        end
    catch
    end
end

function b = nearestBlock(n)
    b = [];
    while ~isempty(n)
        if strcmp(char(n.getNodeName()),'Block')
            b = n;
            return;
        end
        n = n.getParentNode();
    end
end

function yes = sameJavaNode(a,b)
    yes = false;
    if isempty(a) || isempty(b), return; end
    try
        yes = a.isSameNode(b);
    catch
        yes = isequal(a,b);
    end
end

function name = nearestMaskParameterName(n,stopBlock)
    name = '';
    n = n.getParentNode();
    while ~isempty(n) && ~sameJavaNode(n,stopBlock)
        tag = char(n.getNodeName());
        if any(strcmp(tag,{'Parameter','MaskParameter'}))
            name = nodeAttr(n,'Name');
            return;
        end
        n = n.getParentNode();
    end
end

function yes = hasTerm(value,pattern)
    yes = ~isempty(regexpi(char(value),pattern,'once'));
end

function s = trimText(s)
    s = strtrim(regexprep(char(s),'\s+',' '));
end

function s = limitText(s,maxLength)
    if numel(s)>maxLength
        s = [s(1:maxLength-3) '...'];
    end
end

function cleanTemporaryDirectory(p)
    if isfolder(p)
        try, rmdir(p,'s'); catch, end
    end
end
