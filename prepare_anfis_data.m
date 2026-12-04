%% ANFIS Data Preparation Script (Fixed for Timeseries Objects)
% Run this AFTER your Simulink simulation has finished.

channels = {'x', 'y', 'z', 'phi', 'theta', 'psi'};
terms    = {'p', 'i', 'd'};

fprintf('Extracting timeseries data from the "out" object for ANFIS training...\n\n');

% Get a list of all logged variable names inside the out object
allVars = out.who;

for c = 1:length(channels)
    for t = 1:length(terms)
        % Target variable name inside the out object (e.g., p_theta)
        innerVarName = sprintf('%s_%s', terms{t}, channels{c});
        
        % Check if the variable exists in the logged output list
        if ismember(innerVarName, allVars)
            % Extract the timeseries object
            tsObject = out.get(innerVarName);
            
            % Extract the numeric data matrix from the timeseries object
            if isa(tsObject, 'timeseries')
                rawData = tsObject.Data;
            else
                rawData = tsObject; % Fallback if it's already a matrix
            end
            
            % Columns 1 & 2 are inputs [e, de], column 3 is output
            inputs  = rawData(:, 1:2);
            outputs = rawData(:, 3);
            
            anfis_ready_data = [inputs, outputs];
            
            % Assign a clean training dataset name (e.g., data_theta_p)
            finalName = sprintf('data_%s_%s', channels{c}, terms{t});
            assignin('base', finalName, anfis_ready_data);
            
            fprintf('Created: %-12s -> Size: %dx%d\n', finalName, size(anfis_ready_data, 1), size(anfis_ready_data, 2));
        else
            warning('Could not find logged signal "%s" inside the "out" object.', innerVarName);
        end
    end
end
fprintf('\nSuccess! Your "data_*" variables are ready. Open neuroFuzzyDesigner to start.\n');
