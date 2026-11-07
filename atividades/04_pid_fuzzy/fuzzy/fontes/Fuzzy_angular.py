import numpy as np
import skfuzzy as fuzz
from skfuzzy import control as ctrl
from time import sleep

# New Antecedent/Consequent objects hold universe variables and membership
# functions
entradaY = ctrl.Antecedent(np.arange(-10, 10, 0.05), 'DistanciaY')
saidaAngular = ctrl.Consequent(np.arange(-0.8,0.8, 0.005), 'velocidadeAngular')

# Auto-membership function population is possible with .automf(3, 5, or 7)
entradaY["Muito Esquerda"] = fuzz.trapmf(entradaY.universe, [-10, -9, -0.6, -0.15]);
entradaY["Esquerda"] = fuzz.trimf(entradaY.universe, [-0.6, -0.15, 0]);
entradaY["Centro"] = fuzz.trimf(entradaY.universe, [ -0.15, 0, 0.15]);
entradaY["Direita"] =fuzz.trimf(entradaY.universe, [ 0, 0.15, 0.6]);
entradaY["Muito Direita"] =   fuzz.trapmf(entradaY.universe, [ 0.15, 0.6,9, 10]);
#entradaY.view()

#Criando as saidas:
saidaAngular.automf(5)
#saidaAngular.view();
#

# Custom membership functions can be built interactively with a familiar,
# Pythonic API


# You can see how these look with .view()


#endtradaLinear.view()
#tip.view()

rule1 = ctrl.Rule(entradaY['Muito Esquerda'], saidaAngular['poor'])
rule2 = ctrl.Rule(entradaY['Esquerda'], saidaAngular['mediocre'])
rule3 = ctrl.Rule(entradaY['Centro'], saidaAngular['average'])
rule4 = ctrl.Rule(entradaY['Direita'], saidaAngular['decent'])
rule5 = ctrl.Rule(entradaY['Muito Direita'], saidaAngular['good'])

#rule1.view()
#rule2.view()
#rule2.view()

#Control
tipping_ctrl = ctrl.ControlSystem([rule1, rule2, rule3, rule4, rule5])
#input("Pressione <enter> para continuar")





