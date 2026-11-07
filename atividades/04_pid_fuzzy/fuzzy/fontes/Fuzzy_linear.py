import numpy as np
import skfuzzy as fuzz
from skfuzzy import control as ctrl
from time import sleep

# New Antecedent/Consequent objects hold universe variables and membership
# functions
endtradaX = ctrl.Antecedent(np.arange(0, 4, 0.5), 'DistanciaX')
saidaLinear = ctrl.Consequent(np.arange(-0.6,0.6, 0.005), 'velocidadeLinear')

# Auto-membership function population is possible with .automf(3, 5, or 7)
endtradaX["Muito Perto"] = fuzz.trapmf(endtradaX.universe, [-10, -5, 0, 0.8]);
endtradaX["Perto"] = fuzz.trimf(endtradaX.universe, [0.4, 0.8, 1.2,]);
endtradaX["Bom"] = fuzz.trimf(endtradaX.universe, [ 0.8, 1.2, 1.6]);
endtradaX["Longe"] =fuzz.trimf(endtradaX.universe, [ 1.2, 1.6 , 2.0]);
endtradaX["Muito Longe"] =   fuzz.trapmf(endtradaX.universe, [ 1.6 , 2.0, 4,10]);
#endtradaX.view()

#Saida
saidaLinear.automf(5)
#saidaLinear.view();


#Regras
'''
rule1 = ctrl.Rule(endtradaX['Muito Perto'], saidaLinear['poor'])
rule2 = ctrl.Rule(endtradaX['Perto'], saidaLinear['mediocre'])
rule3 = ctrl.Rule(endtradaX['Bom'], saidaLinear['average'])
rule4 = ctrl.Rule(endtradaX['Longe'], saidaLinear['decent'])
rule5 = ctrl.Rule(endtradaX['Muito Longe'], saidaLinear['good'])
'''

rule1 = ctrl.Rule(endtradaX['Muito Perto'], saidaLinear['average'])
rule2 = ctrl.Rule(endtradaX['Perto'], saidaLinear['decent'])
rule3 = ctrl.Rule(endtradaX['Bom'], saidaLinear['good'])
rule4 = ctrl.Rule(endtradaX['Longe'], saidaLinear['good'])
rule5 = ctrl.Rule(endtradaX['Muito Longe'], saidaLinear['good'])

#rule1.view()
#rule2.view()
#rule2.view()

#Control
tipping_ctrl = ctrl.ControlSystem([rule1, rule2, rule3, rule4, rule5])
#input("Pressione <enter> para continuar")





