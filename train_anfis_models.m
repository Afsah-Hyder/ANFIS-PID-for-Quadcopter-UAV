%% Automated Multi-Loop ANFIS Training Script
% This script replaces doing it manually 18 times in the app.
% Make sure your 'data_*' variables are still in your workspace.

channels = {'x', 'y', 'z', 'phi', 'theta', 'psi'};
terms    = {'p', 'i', 'd'};
epochs   = 200;

% Structure to hold all finished fuzzy controllers
anfis_models = struct();

fprintf('Starting Automated Parallel ANFIS Training (500 epochs per loop)...\n');
fprintf('This will take a few minutes as it trains all 18 networks.\n\n');

for c = 1:length(channels)
    for t = 1:length(terms)
        dataName = sprintf('data_%s_%s', channels{c}, terms{t});
        fisName  = sprintf('fis_%s_%s', channels{c}, terms{t});

        if exist(dataName, 'var')
            fprintf('--- Training %s using %s ---\n', fisName, dataName);
            trainData = eval(dataName);

            % 1. Create the initial Grid Partition FIS Structure (7 MFs, Gauss, Linear)
            go = genfisOptions('GridPartition');
            go.NumMembershipFunctions = 7;
            go.InputMembershipFunctionType = 'gaussmf';
            go.OutputMembershipFunctionType = 'linear';

            % Separate input [e, de] from target output
            X_in = trainData(:, 1:2);
            Y_out = trainData(:, 3);
            initial_fis = genfis(X_in, Y_out, go);

            % 2. Setup the training options (500 Epochs, silent display to stay fast)
            ao = anfisOptions('InitialFIS', initial_fis, ...
                'EpochNumber', epochs, ...
                'DisplayANFISInformation', 0, ...
                'DisplayErrorValues', 0, ...
                'DisplayStepSize', 0, ...
                'DisplayFinalResults', 0);

            % 3. Run the ANFIS training algorithm
            try
                trained_fis = anfis(trainData, ao);

                % Save into our structure and workspace
                anfis_models.(fisName) = trained_fis;
                assignin('base', fisName, trained_fis);
                fprintf('Successfully completed and saved: %s\n\n', fisName);
            catch ME
                warning('Failed training for %s. Message: %s', fisName, ME.message);
            end
        else
            warning('Dataset %s not found in workspace.', dataName);
        end
    end
end

% 4. Save everything to a hard file so you never lose them
save('trained_quad_anfis.mat', '-struct', 'anfis_models');
fprintf('==================================================\n');
fprintf('ALL DONE! All trained systems saved to "trained_quad_anfis.mat"\n');
fprintf('==================================================\n');
