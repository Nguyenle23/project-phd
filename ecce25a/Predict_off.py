import numpy as np
import joblib

def predict_with_rf(BattSOC, BattCurr_DCDC, BattVol_DCDC, FCCurr_DCDC, FCVol_DCDC, VehSpdFdbk, P_EM, P_FC_Prev, P_Aux):
    """
    Receives 9 scalar inputs, returns a numpy.ndarray of shape (1,)
    containing the RF prediction.
    """
    # Load model and scaler (assumes these .pkl files are in the same folder):
    rf_model       = joblib.load('rf_model.pkl')
    feature_scaler = joblib.load('feature_scaler.pkl')

    # Build a (1×9) array from the nine inputs:
    X = np.array([[BattSOC,
                   BattCurr_DCDC,
                   BattVol_DCDC,
                   FCCurr_DCDC,
                   FCVol_DCDC,
                   VehSpdFdbk,
                   P_EM,
                   P_FC_Prev,
                   P_Aux]])

    # Scale it:
    X_scaled = feature_scaler.transform(X)

    # Predict (returns array of shape (1,))
    y_pred = rf_model.predict(X_scaled)

    return y_pred